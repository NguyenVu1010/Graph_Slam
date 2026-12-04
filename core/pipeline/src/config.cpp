#include "mss/pipeline/config.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

namespace mss::pipeline {
namespace {

using common::Pose;
using common::Result;
using common::Vec3;

constexpr double kRadPerDeg = EIGEN_PI / 180.0;
// Quaternions in YAML must be unit length within this (ADR-008); not a tunable.
constexpr double kQuaternionNormTol = 1e-6;

// Accumulated `<dotted.key>: <reason>` problems. Duplicates are dropped.
class Errors {
 public:
  void add(const std::string& key, const std::string& reason) {
    for (const auto& e : entries_) {
      if (e.first == key && e.second == reason) {
        return;
      }
    }
    entries_.emplace_back(key, reason);
  }
  bool empty() const { return entries_.empty(); }
  const std::vector<std::pair<std::string, std::string>>& entries() const { return entries_; }

 private:
  std::vector<std::pair<std::string, std::string>> entries_;
};

std::string kind_name(const YAML::Node& node) {
  switch (node.Type()) {
    case YAML::NodeType::Null:
      return "null";
    case YAML::NodeType::Scalar:
      return "scalar";
    case YAML::NodeType::Sequence:
      return "sequence";
    case YAML::NodeType::Map:
      return "mapping";
    case YAML::NodeType::Undefined:
      break;
  }
  return "undefined";
}

std::string describe(const YAML::Node& node) {
  if (node.IsScalar()) {
    return "'" + node.Scalar() + "'";
  }
  return "a " + kind_name(node);
}

std::string join_key(const std::string& prefix, const std::string& key) {
  return prefix.empty() ? key : prefix + "." + key;
}

// Keys removed from the config: what replaces them, instead of the generic "unknown key".
std::string unknown_key_reason(const std::string& path, const std::string& generic) {
  static const std::string kFrontendMinInfo = "gnss.align_yaw_frontend_min_info";
  if (path.size() >= kFrontendMinInfo.size() &&
      path.compare(
          path.size() - kFrontendMinInfo.size(), kFrontendMinInfo.size(), kFrontendMinInfo) == 0) {
    return "removed in backlog G3; the track-yaw front-end gate is degeneracy.eig_threshold on "
           "the marginal information along the travel axis (gnss.md section 5.3)";
  }
  return generic;
}

// Lookup that never inserts (non-const operator[] would).
YAML::Node child(const YAML::Node& map, const std::string& key) {
  const YAML::Node& const_map = map;
  return const_map[key];
}

// Deep-merges `over` into `base` (mutated in place), with the semantics of
// sim/mss_sim/config_overlay.py: overlay wins; a key absent from base is an error; a mapping
// only replaces a mapping and a scalar only a scalar, except that a null base takes anything.
void merge_overlay(YAML::Node base,
                   const YAML::Node& over,
                   const std::string& prefix,
                   Errors& errors) {
  for (const auto& kv : over) {
    const std::string key = kv.first.Scalar();
    const std::string path = join_key(prefix, key);
    const YAML::Node current = child(base, key);
    const YAML::Node& value = kv.second;
    if (!current.IsDefined()) {
      errors.add(path, unknown_key_reason(path, "unknown key (not in base config)"));
    } else if (current.IsMap() && value.IsMap()) {
      merge_overlay(base[key], value, path, errors);
    } else if (current.IsNull() || current.Type() == value.Type()) {
      base[key] = YAML::Clone(value);
    } else {
      errors.add(path,
                 "overlay type mismatch: base is a " + kind_name(current) + ", overlay is a " +
                     kind_name(value));
    }
  }
}

enum class Range {
  kAny,
  kPositive,
  kNonNegative,
  kAtLeastOne,
  kAtLeastTwo,
  kUnitHalfOpen,
  kUnitOpenClosed,
  kUnitOpen,
  kHalfTurnDeg,
  kOffOrAtLeastMillimetre,
  kAboveOne
};

template <typename T>
bool in_range(T value, Range range) {
  switch (range) {
    case Range::kAny:
      return true;
    case Range::kPositive:
      return value > T{0};
    case Range::kNonNegative:
      return value >= T{0};
    case Range::kAtLeastOne:
      return value >= T{1};
    case Range::kAtLeastTwo:
      return value >= T{2};
    case Range::kUnitHalfOpen:
      return value >= T{0} && value < T{1};
    case Range::kUnitOpenClosed:
      return value > T{0} && value <= T{1};
    case Range::kUnitOpen:
      return value > T{0} && value < T{1};
    case Range::kHalfTurnDeg:
      return value > T{0} && value <= T{180};
    case Range::kOffOrAtLeastMillimetre:
      // 0 = off; otherwise >= 1 mm (a smaller cell overflows the int64 voxel index).
      return value == T{0} || value >= static_cast<T>(0.001);
    case Range::kAboveOne:
      return value > T{1};
  }
  return false;
}

const char* range_text(Range range) {
  switch (range) {
    case Range::kAny:
      break;
    case Range::kPositive:
      return "must be > 0";
    case Range::kNonNegative:
      return "must be >= 0";
    case Range::kAtLeastOne:
      return "must be >= 1";
    case Range::kAtLeastTwo:
      return "must be >= 2";
    case Range::kUnitHalfOpen:
      return "must be in [0, 1)";
    case Range::kUnitOpenClosed:
      return "must be in (0, 1]";
    case Range::kUnitOpen:
      return "must be in (0, 1)";
    case Range::kHalfTurnDeg:
      return "must be in (0, 180]";
    case Range::kOffOrAtLeastMillimetre:
      return "must be 0 (off) or >= 0.001 (1 mm)";
    case Range::kAboveOne:
      return "must be > 1";
  }
  return "";
}

template <typename T>
const char* type_name() {
  if constexpr (std::is_same_v<T, bool>) {
    return "a boolean";
  } else if constexpr (std::is_same_v<T, std::string>) {
    return "a string";
  } else if constexpr (std::is_floating_point_v<T>) {
    return "a number";
  } else if constexpr (std::is_unsigned_v<T>) {
    return "a non-negative integer";
  } else {
    return "an integer";
  }
}

// Reads typed fields by dotted key from the merged parameter tree, recording every problem
// and every key it consumed, so that unconsumed keys can be reported as unknown.
class Reader {
 public:
  Reader(YAML::Node root, Errors& errors) : root_(std::move(root)), errors_(errors) {}

  // Reads a scalar; `out` is assigned only if the key exists, has the type and is in range.
  template <typename T>
  bool field(const std::string& key, T& out, Range range = Range::kAny) {
    const std::optional<YAML::Node> node = find(key);
    if (!node) {
      return false;
    }
    T value{};
    if (!decode(*node, value)) {
      errors_.add(key, std::string("expected ") + type_name<T>() + ", got " + describe(*node));
      return false;
    }
    if constexpr (std::is_arithmetic_v<T> && !std::is_same_v<T, bool>) {
      if (!in_range(value, range)) {
        errors_.add(key, std::string(range_text(range)) + " (got " + node->Scalar() + ")");
        return false;
      }
    }
    out = value;
    return true;
  }

  // A string key that must be one of `options` (name -> value); `out` unchanged otherwise.
  template <typename E>
  void choice(const std::string& key,
              E& out,
              const std::vector<std::pair<std::string, E>>& options) {
    std::string name;
    if (!field(key, name)) {
      return;
    }
    std::string names;
    for (const auto& [n, v] : options) {
      if (n == name) {
        out = v;
        return;
      }
      names += (names.empty() ? "" : ", ") + n;
    }
    errors_.add(key, "must be one of " + names + " (got " + name + ")");
  }

  // A condition between fields, checked after they are read: an error for `key` when false.
  void check(const std::string& key, bool ok, const std::string& what) {
    if (!ok) {
      errors_.add(key, what);
    }
  }

  // YAML key `<name>_deg` (degrees) -> `out` in radians (struct field `<name>_rad`).
  void angle_deg(const std::string& key, double& out, Range range = Range::kAny) {
    double deg = 0.0;
    if (field(key, deg, range)) {
      out = deg * kRadPerDeg;
    }
  }

  void vec3(const std::string& key, Vec3& out) {
    Vec3 v = Vec3::Zero();
    if (sequence(key, v.data(), 3)) {
      out = v;
    }
  }

  // `<key>.translation_m` [x, y, z] and `<key>.quaternion_wxyz` [w, x, y, z] -> Pose.
  void pose(const std::string& key, Pose& out) {
    Pose pose;
    const bool translation_ok = sequence(key + ".translation_m", pose.p.data(), 3);
    const std::string q_key = key + ".quaternion_wxyz";
    std::array<double, 4> wxyz{1.0, 0.0, 0.0, 0.0};
    bool rotation_ok = sequence(q_key, wxyz.data(), wxyz.size());
    if (rotation_ok) {
      // Hamilton order: Eigen::Quaterniond(w, x, y, z).
      const Eigen::Quaterniond q(wxyz[0], wxyz[1], wxyz[2], wxyz[3]);
      const double norm = q.norm();
      if (std::abs(norm - 1.0) > kQuaternionNormTol) {
        std::ostringstream os;
        os.precision(9);
        os << "quaternion norm " << norm << " differs from 1 by more than " << kQuaternionNormTol;
        errors_.add(q_key, os.str());
        rotation_ok = false;
      } else {
        pose.R = q.normalized().toRotationMatrix();
      }
    }
    if (translation_ok && rotation_ok) {
      out = pose;
    }
  }

  // Reports every key of the tree that no field consumed, in document order.
  void report_unknown() { walk(root_, ""); }

 private:
  template <typename T>
  static bool decode(const YAML::Node& node, T& value) {
    if (!node.IsScalar() || !YAML::convert<T>::decode(node, value)) {
      return false;
    }
    if constexpr (std::is_floating_point_v<T>) {
      return std::isfinite(value);
    }
    return true;
  }

  bool sequence(const std::string& key, double* out, std::size_t n) {
    const std::optional<YAML::Node> node = find(key);
    if (!node) {
      return false;
    }
    bool ok = node->IsSequence() && node->size() == n;
    for (std::size_t i = 0; ok && i < n; ++i) {
      ok = decode((*node)[i], out[i]);
    }
    if (!ok) {
      errors_.add(key,
                  "expected a sequence of " + std::to_string(n) + " finite numbers, got " +
                      describe(*node));
    }
    return ok;
  }

  // Returns the node at `key`, or nullopt after recording the problem.
  std::optional<YAML::Node> find(const std::string& key) {
    consumed_.insert(key);
    YAML::Node node = root_;
    std::string path;
    std::size_t start = 0;
    while (true) {
      const std::size_t dot = key.find('.', start);
      const std::string part = key.substr(start, dot == std::string::npos ? dot : dot - start);
      if (!node.IsMap()) {
        if (!path.empty()) {
          consumed_.insert(path);
        }
        errors_.add(path, "expected a mapping, got " + describe(node));
        return std::nullopt;
      }
      path = join_key(path, part);
      const YAML::Node next = child(node, part);
      if (!next.IsDefined()) {
        errors_.add(key, "missing key");
        return std::nullopt;
      }
      node.reset(next);  // rebind; `node = next` would overwrite the tree through the reference
      if (dot == std::string::npos) {
        return node;
      }
      start = dot + 1;
    }
  }

  bool has_consumed_below(const std::string& prefix) const {
    const std::string lower = prefix + ".";
    const auto it = consumed_.lower_bound(lower);
    return it != consumed_.end() && it->compare(0, lower.size(), lower) == 0;
  }

  void walk(const YAML::Node& node, const std::string& path) {
    if (!path.empty() && consumed_.count(path) != 0) {
      return;
    }
    if (node.IsMap() && (path.empty() || has_consumed_below(path))) {
      for (const auto& kv : node) {
        walk(kv.second, join_key(path, kv.first.Scalar()));
      }
      return;
    }
    errors_.add(path, unknown_key_reason(path, "unknown key"));
  }

  YAML::Node root_;
  Errors& errors_;
  std::set<std::string> consumed_;
};

// Pre-order position of every key path in the document, for ordering error lines.
void index_keys(const YAML::Node& node,
                const std::string& path,
                std::map<std::string, std::size_t>& order) {
  if (!node.IsMap()) {
    return;
  }
  for (const auto& kv : node) {
    const std::string key = join_key(path, kv.first.Scalar());
    order.emplace(key, order.size());
    index_keys(kv.second, key, order);
  }
}

// Joins the errors into one message, one line per problem, in document order. A key that is
// not in the document (missing, or unknown in the overlay) sorts with its nearest ancestor.
std::string format_errors(const Errors& errors, const YAML::Node& doc) {
  std::map<std::string, std::size_t> order;
  index_keys(doc, "", order);
  auto position = [&order](std::string key) {
    while (!key.empty()) {
      const auto it = order.find(key);
      if (it != order.end()) {
        return it->second;
      }
      const std::size_t dot = key.rfind('.');
      key = dot == std::string::npos ? std::string() : key.substr(0, dot);
    }
    return std::size_t{0};
  };
  std::vector<std::pair<std::string, std::string>> entries = errors.entries();
  std::stable_sort(entries.begin(), entries.end(), [&position](const auto& a, const auto& b) {
    return position(a.first) < position(b.first);
  });
  std::string message;
  for (const auto& e : entries) {
    if (!message.empty()) {
      message += "\n";
    }
    message += e.first + ": " + e.second;
  }
  return message;
}

// Parses `text` and returns its `mss_node.ros__parameters` mapping. Throws YAML::Exception on
// malformed YAML (caught by the caller).
Result<YAML::Node> parameters(const std::string& text, const std::string& source) {
  const YAML::Node doc = YAML::Load(text);
  const YAML::Node node = doc.IsMap() ? child(doc, "mss_node") : YAML::Node();
  const YAML::Node params =
      node.IsDefined() && node.IsMap() ? child(node, "ros__parameters") : YAML::Node();
  if (!params.IsDefined() || !params.IsMap()) {
    return Result<YAML::Node>::error(source +
                                     ": mss_node.ros__parameters is missing or not a mapping");
  }
  return Result<YAML::Node>::ok(params);
}

Config read_config(Reader& r) {
  Config c;
  r.field("deterministic", c.deterministic);
  r.field("random_seed", c.random_seed);

  r.field("frames.world", c.frames.world);
  r.field("frames.body", c.frames.body);
  r.field("frames.lidar", c.frames.lidar);
  r.field("frames.gnss", c.frames.gnss);
  r.pose("frames.T_b_l", c.frames.T_b_l);
  r.pose("frames.T_b_o", c.frames.T_b_o);
  r.vec3("frames.p_b_g_m", c.frames.p_b_g);

  r.field("imu.rate_hz", c.imu.rate_hz, Range::kPositive);
  // Zero IMU noise would make the preintegration covariance singular: strictly positive.
  r.field("imu.acc_noise_density", c.imu.acc_noise_density, Range::kPositive);
  r.field("imu.gyro_noise_density", c.imu.gyro_noise_density, Range::kPositive);
  r.field("imu.acc_random_walk", c.imu.acc_random_walk, Range::kPositive);
  r.field("imu.gyro_random_walk", c.imu.gyro_random_walk, Range::kPositive);
  r.field("imu.gravity_mps2", c.imu.gravity_mps2);
  r.field("imu.init_window_s", c.imu.init_window_s);
  r.field("imu.init_max_acc_std_mps2", c.imu.init_max_acc_std_mps2);
  r.field("imu.init_max_gyro_std_radps", c.imu.init_max_gyro_std_radps);
  r.field("imu.init_max_mean_gyro_radps", c.imu.init_max_mean_gyro_radps, Range::kPositive);
  r.field("imu.init_max_wheel_speed_mps", c.imu.init_max_wheel_speed_mps, Range::kPositive);
  r.field("imu.init_gravity_check_sigma", c.imu.init_gravity_check_sigma, Range::kPositive);
  r.field("imu.init_level_start", c.imu.init_level_start);
  r.field("imu.init_level_max_bias_mps2", c.imu.init_level_max_bias_mps2, Range::kPositive);

  r.field("gnss.enabled", c.gnss.enabled);
  r.field("gnss.sigma_h_m", c.gnss.sigma_h_m, Range::kNonNegative);
  r.field("gnss.sigma_v_m", c.gnss.sigma_v_m, Range::kNonNegative);
  r.field("gnss.max_cov_m2", c.gnss.max_cov_m2, Range::kPositive);
  r.field("gnss.align_min_pairs", c.gnss.align_min_pairs, Range::kAtLeastOne);
  r.field("gnss.align_min_spread_m", c.gnss.align_min_spread_m, Range::kPositive);
  r.field("gnss.align_check_yaw_sigma", c.gnss.align_check_yaw_sigma);
  r.field("gnss.align_yaw_sigma_frontend_cov", c.gnss.align_yaw_sigma_frontend_cov);
  r.field("gnss.chi2_gate", c.gnss.chi2_gate, Range::kPositive);
  r.field("gnss.max_consecutive_rejects", c.gnss.max_consecutive_rejects, Range::kAtLeastOne);
  r.field("gnss.attach_prealign_fixes", c.gnss.attach_prealign_fixes);
  r.field("gnss.prealign_max_fixes", c.gnss.prealign_max_fixes, Range::kAtLeastOne);
  r.field("gnss.align_yaw_from_track", c.gnss.align_yaw_from_track);
  r.field("gnss.align_yaw_chunk_fixes", c.gnss.align_yaw_chunk_fixes, Range::kAtLeastTwo);
  r.angle_deg("gnss.align_yaw_max_sigma_deg", c.gnss.align_yaw_max_sigma_rad, Range::kPositive);
  r.field("gnss.align_yaw_min_track_m", c.gnss.align_yaw_min_track_m, Range::kPositive);
  r.field("gnss.align_yaw_min_coherence", c.gnss.align_yaw_min_coherence, Range::kUnitOpenClosed);
  r.angle_deg("gnss.align_yaw_max_turn_deg", c.gnss.align_yaw_max_turn_rad, Range::kHalfTurnDeg);
  r.field("gnss.align_yaw_min_var_m2", c.gnss.align_yaw_min_var_m2, Range::kPositive);
  r.field(
      "gnss.align_yaw_min_wheel_travel_m", c.gnss.align_yaw_min_wheel_travel_m, Range::kPositive);
  r.field("gnss.align_yaw_reverse_nsigma", c.gnss.align_yaw_reverse_nsigma, Range::kPositive);
  r.field("gnss.align_yaw_wheel_turns", c.gnss.align_yaw_wheel_turns);
  r.field("gnss.align_yaw_wheel_slip_frac", c.gnss.align_yaw_wheel_slip_frac, Range::kUnitOpen);
  r.field(
      "gnss.align_yaw_min_track_wheel_m", c.gnss.align_yaw_min_track_wheel_m, Range::kNonNegative);
  r.field("gnss.align_yaw_wheel_restart_m", c.gnss.align_yaw_wheel_restart_m, Range::kPositive);
  if (r.field("gnss.align_yaw_wheel_max_gap_fixes",
              c.gnss.align_yaw_wheel_max_gap_fixes,
              Range::kNonNegative)) {
    r.check("gnss.align_yaw_wheel_max_gap_fixes",
            2 * c.gnss.align_yaw_wheel_max_gap_fixes < c.gnss.align_yaw_chunk_fixes,
            "must be < align_yaw_chunk_fixes / 2");
  }
  r.field(
      "gnss.align_yaw_merge_max_chunks", c.gnss.align_yaw_merge_max_chunks, Range::kNonNegative);
  r.field("gnss.align_yaw_frontend_travel", c.gnss.align_yaw_frontend_travel);
  r.field("gnss.align_yaw_wheel_gap_periods", c.gnss.align_yaw_wheel_gap_periods, Range::kAboveOne);
  r.field(
      "gnss.align_yaw_drift_var_m2_per_s", c.gnss.align_yaw_drift_var_m2_per_s, Range::kPositive);
  r.angle_deg(
      "gnss.align_yaw_path_min_turn_deg", c.gnss.align_yaw_path_min_turn_rad, Range::kHalfTurnDeg);

  r.field("wheel_odom.enabled", c.wheel_odom.enabled);
  r.field("wheel_odom.wheel_radius_m", c.wheel_odom.wheel_radius_m);
  r.field("wheel_odom.track_m", c.wheel_odom.track_m);
  r.field("wheel_odom.speed_sigma_mps", c.wheel_odom.speed_sigma_mps, Range::kNonNegative);
  r.field(
      "wheel_odom.yaw_rate_sigma_radps", c.wheel_odom.yaw_rate_sigma_radps, Range::kNonNegative);

  r.field("lidar.range_sigma_m", c.lidar.range_sigma_m, Range::kNonNegative);

  r.field("preprocess.min_range_m", c.preprocess.min_range_m);
  r.field("preprocess.max_range_m", c.preprocess.max_range_m);
  r.field("preprocess.downsample_voxel_m", c.preprocess.downsample_voxel_m);
  r.field("preprocess.deskew_enabled", c.preprocess.deskew_enabled);

  r.field("map.voxel_m", c.map.voxel_m, Range::kPositive);
  r.field("map.max_points_per_voxel", c.map.max_points_per_voxel, Range::kPositive);
  r.field("map.min_point_dist_m", c.map.min_point_dist_m, Range::kNonNegative);
  r.field("map.knn_k", c.map.knn_k, Range::kPositive);
  r.field("map.prune_radius_m", c.map.prune_radius_m, Range::kPositive);
  r.field("map.prune_period_s", c.map.prune_period_s, Range::kPositive);
  r.field("map.max_voxels", c.map.max_voxels, Range::kPositive);
  r.field("map.keyframe_voxel_m", c.map.keyframe_voxel_m, Range::kPositive);
  r.field("map.max_keyframes", c.map.max_keyframes, Range::kPositive);
  r.field("map.window_keyframes", c.map.window_keyframes, Range::kPositive);
  r.field("map.rebuild_trans_m", c.map.rebuild_trans_m, Range::kPositive);
  r.angle_deg("map.rebuild_rot_deg", c.map.rebuild_rot_rad, Range::kPositive);
  r.field("map_export.voxel_m", c.map_export.voxel_m, Range::kOffOrAtLeastMillimetre);

  r.field("scan_match.max_iterations", c.scan_match.max_iterations, Range::kPositive);
  r.field("scan_match.rot_tol_rad", c.scan_match.rot_tol_rad);
  r.field("scan_match.trans_tol_m", c.scan_match.trans_tol_m);
  r.field("scan_match.max_corr_dist_m", c.scan_match.max_corr_dist_m);
  r.field("scan_match.plane_rms_max_m", c.scan_match.plane_rms_max_m);
  r.field("scan_match.plane_min_eig_ratio", c.scan_match.plane_min_eig_ratio, Range::kUnitHalfOpen);
  r.field("scan_match.min_mid_eig_ratio", c.scan_match.min_mid_eig_ratio, Range::kUnitHalfOpen);
  r.field("scan_match.robust_huber_delta_m", c.scan_match.robust_huber_delta_m);
  r.field("scan_match.min_inliers", c.scan_match.min_inliers);
  r.field("scan_match.cov_scale", c.scan_match.cov_scale);
  // Floor on the residual sigma: a zero floor would allow a zero (singular) covariance.
  r.field("scan_match.min_residual_sigma_m", c.scan_match.min_residual_sigma_m, Range::kPositive);
  r.field("scan_match.unobserved_var_m2", c.scan_match.unobserved_var_m2, Range::kPositive);
  r.field("scan_match.unobserved_var_rad2", c.scan_match.unobserved_var_rad2, Range::kPositive);

  r.field("degeneracy.enabled", c.degeneracy.enabled);
  if (r.field("degeneracy.eig_threshold", c.degeneracy.eig_threshold, Range::kNonNegative)) {
    // Backlog G3: the track-yaw front-end gate compares the marginal information along the
    // travel axis with this threshold; 0 would pass every scan, a dead-reckoned axis included.
    r.check("degeneracy.eig_threshold",
            !(c.gnss.align_yaw_from_track && c.gnss.align_yaw_frontend_travel) ||
                c.degeneracy.eig_threshold > 0.0,
            "must be > 0 with gnss.align_yaw_from_track and gnss.align_yaw_frontend_travel (the "
            "track-yaw front-end gate's threshold)");
  }
  r.field("degeneracy.relax_factor", c.degeneracy.relax_factor, Range::kAtLeastOne);

  r.field("loop_closure.enabled", c.loop_closure.enabled);
  // ADR-026. Ranges are checked whether or not the flag is on (the shipped values pass).
  r.field("loop_closure.search_radius_m", c.loop_closure.search_radius_m, Range::kPositive);
  r.field("loop_closure.min_time_gap_s", c.loop_closure.min_time_gap_s, Range::kNonNegative);
  r.field("loop_closure.max_candidates", c.loop_closure.max_candidates, Range::kAtLeastOne);
  r.field("loop_closure.place_search", c.loop_closure.place_search);
  if (r.field("loop_closure.place_search_max_ranked",
              c.loop_closure.place_search_max_ranked,
              Range::kAtLeastOne)) {
    r.check("loop_closure.place_search_max_ranked",
            c.loop_closure.place_search_max_ranked >= c.loop_closure.max_candidates,
            "must be >= loop_closure.max_candidates");
  }
  r.field("loop_closure.place_search_sc_ratio",
          c.loop_closure.place_search_sc_ratio,
          Range::kUnitOpenClosed);
  r.field("loop_closure.place_search_min_separation_m",
          c.loop_closure.place_search_min_separation_m,
          Range::kPositive);
  r.field("loop_closure.place_search_drift_ratio",
          c.loop_closure.place_search_drift_ratio,
          Range::kPositive);
  r.angle_deg("loop_closure.place_search_cache_tilt_deg",
              c.loop_closure.place_search_cache_tilt_rad,
              Range::kPositive);
  r.field("loop_closure.min_interval_keyframes",
          c.loop_closure.min_interval_keyframes,
          Range::kNonNegative);
  r.field("loop_closure.submap_keyframes", c.loop_closure.submap_keyframes, Range::kNonNegative);
  r.field("loop_closure.submap_max_voxels", c.loop_closure.submap_max_voxels, Range::kPositive);
  r.field("loop_closure.sc_rings", c.loop_closure.sc_rings, Range::kAtLeastOne);
  if (r.field("loop_closure.sc_sectors", c.loop_closure.sc_sectors)) {
    r.check("loop_closure.sc_sectors", c.loop_closure.sc_sectors >= 4, "must be >= 4");
  }
  r.field("loop_closure.sc_max_range_m", c.loop_closure.sc_max_range_m, Range::kPositive);
  r.field("loop_closure.sc_height_offset_m", c.loop_closure.sc_height_offset_m, Range::kPositive);
  r.field("loop_closure.sc_max_distance", c.loop_closure.sc_max_distance, Range::kUnitOpenClosed);
  r.field("loop_closure.icp_max_iterations", c.loop_closure.icp_max_iterations, Range::kPositive);
  r.field("loop_closure.icp_max_corr_dist_m", c.loop_closure.icp_max_corr_dist_m, Range::kPositive);
  r.field("loop_closure.inlier_dist_m", c.loop_closure.inlier_dist_m, Range::kPositive);
  r.field("loop_closure.min_inlier_ratio", c.loop_closure.min_inlier_ratio, Range::kUnitOpenClosed);
  r.field("loop_closure.max_rms_m", c.loop_closure.max_rms_m, Range::kPositive);
  r.field("loop_closure.min_hessian_eig", c.loop_closure.min_hessian_eig, Range::kPositive);
  r.field("loop_closure.cov_floor_m", c.loop_closure.cov_floor_m, Range::kPositive);
  r.angle_deg("loop_closure.cov_floor_deg", c.loop_closure.cov_floor_rad, Range::kPositive);
  r.field("loop_closure.max_correction_m", c.loop_closure.max_correction_m, Range::kPositive);
  r.angle_deg(
      "loop_closure.max_correction_deg", c.loop_closure.max_correction_rad, Range::kPositive);
  r.field(
      "loop_closure.isam_extra_updates", c.loop_closure.isam_extra_updates, Range::kNonNegative);
  r.field(
      "loop_closure.correction_chi2_gate", c.loop_closure.correction_chi2_gate, Range::kPositive);
  r.field("loop_closure.ambiguity_seeds_per_side",
          c.loop_closure.ambiguity_seeds_per_side,
          Range::kNonNegative);
  r.field(
      "loop_closure.ambiguity_seed_step_m", c.loop_closure.ambiguity_seed_step_m, Range::kPositive);
  r.field("loop_closure.ambiguity_min_separation_m",
          c.loop_closure.ambiguity_min_separation_m,
          Range::kPositive);
  r.angle_deg("loop_closure.ambiguity_min_separation_deg",
              c.loop_closure.ambiguity_min_separation_rad,
              Range::kPositive);
  r.field("loop_closure.ambiguity_max_ratio",
          c.loop_closure.ambiguity_max_ratio,
          Range::kUnitOpenClosed);
  r.field(
      "loop_closure.ambiguity_chi2_margin", c.loop_closure.ambiguity_chi2_margin, Range::kPositive);
  r.field("loop_closure.ambiguity_backoff_keyframes",
          c.loop_closure.ambiguity_backoff_keyframes,
          Range::kNonNegative);
  r.field("loop_closure.ambiguity_icp_max_iterations",
          c.loop_closure.ambiguity_icp_max_iterations,
          Range::kPositive);
  if (r.field("loop_closure.ambiguity_prescreen_ratio", c.loop_closure.ambiguity_prescreen_ratio)) {
    r.check("loop_closure.ambiguity_prescreen_ratio",
            c.loop_closure.ambiguity_prescreen_ratio >= 0.0 &&
                c.loop_closure.ambiguity_prescreen_ratio <= 1.0,
            "must be in [0, 1]");
  }
  r.field("loop_closure.graph_covariance_gate", c.loop_closure.graph_covariance_gate);
  r.field("loop_closure.pcm_enabled", c.loop_closure.pcm_enabled);
  r.field("loop_closure.pcm_chi2_gate", c.loop_closure.pcm_chi2_gate, Range::kPositive);
  if (r.field("loop_closure.pcm_odometry_sigma_scale", c.loop_closure.pcm_odometry_sigma_scale)) {
    r.check("loop_closure.pcm_odometry_sigma_scale",
            c.loop_closure.pcm_odometry_sigma_scale >= 1.0,
            "must be >= 1");
  }
  r.angle_deg("loop_closure.pcm_yaw_drift_deg_per_m",
              c.loop_closure.pcm_yaw_drift_rad_per_m,
              Range::kNonNegative);
  if (r.field("loop_closure.pcm_max_loops", c.loop_closure.pcm_max_loops, Range::kAtLeastOne)) {
    r.check("loop_closure.pcm_max_loops", c.loop_closure.pcm_max_loops <= 64, "must be <= 64");
  }
  r.field(
      "loop_closure.pcm_max_clique_steps", c.loop_closure.pcm_max_clique_steps, Range::kPositive);
  if (r.field("loop_closure.kernel_release", c.loop_closure.kernel_release)) {
    r.check("loop_closure.kernel_release",
            !c.loop_closure.kernel_release || c.loop_closure.pcm_enabled,
            "needs loop_closure.pcm_enabled (a partner loop counts only when PCM selected both)");
  }
  if (r.field("loop_closure.kernel_release_window_keyframes",
              c.loop_closure.kernel_release_window_keyframes,
              Range::kAtLeastOne)) {
    // Reviews M-1, N-3: every loop within the window must still be held (and so checked) by
    // PCM, not frozen. A PCM-rejected loop skips no keyframes, so up to window + 1 loops can
    // fall in one window: pcm_max_loops must exceed that.
    r.check("loop_closure.kernel_release_window_keyframes",
            !c.loop_closure.kernel_release ||
                c.loop_closure.pcm_max_loops > c.loop_closure.kernel_release_window_keyframes + 1,
            "with kernel_release, loop_closure.pcm_max_loops must be > "
            "kernel_release_window_keyframes + 1 (every partner must still be held by PCM)");
  }
  r.field("loop_closure.kernel_release_min_separation_m",
          c.loop_closure.kernel_release_min_separation_m,
          Range::kPositive);
  r.field("loop_closure.kernel_release_drift_ratio",
          c.loop_closure.kernel_release_drift_ratio,
          Range::kPositive);

  r.field("backend.keyframe_dist_m", c.backend.keyframe_dist_m, Range::kPositive);
  r.angle_deg("backend.keyframe_rot_deg", c.backend.keyframe_rot_rad);
  r.field("backend.relinearize_threshold", c.backend.relinearize_threshold);
  r.field("backend.relinearize_skip", c.backend.relinearize_skip, Range::kPositive);
  r.field("backend.prior_pos_sigma_m", c.backend.prior_pos_sigma_m, Range::kPositive);
  r.angle_deg("backend.prior_rot_sigma_deg", c.backend.prior_rot_sigma_rad, Range::kPositive);
  r.field("backend.prior_vel_sigma_mps", c.backend.prior_vel_sigma_mps, Range::kPositive);
  r.field(
      "backend.prior_bias_acc_sigma_mps2", c.backend.prior_bias_acc_sigma_mps2, Range::kPositive);
  r.field("backend.prior_bias_gyro_sigma_radps",
          c.backend.prior_bias_gyro_sigma_radps,
          Range::kPositive);
  r.field("backend.static_gravity_factor", c.backend.static_gravity_factor);
  r.field(
      "backend.static_gravity_sigma_scale", c.backend.static_gravity_sigma_scale, Range::kPositive);
  r.field("backend.static_gravity_check_keyframes",
          c.backend.static_gravity_check_keyframes,
          Range::kNonNegative);  // 0 = check off
  r.field("backend.static_gravity_chi2_gate", c.backend.static_gravity_chi2_gate, Range::kPositive);
  r.choice("backend.relative_factor",
           c.backend.relative_factor,
           {{"between", backend::RelativeFactor::kBetween},
            {"se3_exact", backend::RelativeFactor::kSe3Exact},
            {"decoupled", backend::RelativeFactor::kDecoupled}});
  r.field("backend.gnss_frame_variable", c.backend.gnss_frame_variable);
  r.angle_deg(
      "backend.gnss_frame_tilt_sigma_deg", c.backend.gnss_frame_tilt_sigma_rad, Range::kPositive);
  r.angle_deg(
      "backend.gnss_frame_yaw_sigma_deg", c.backend.gnss_frame_yaw_sigma_rad, Range::kPositive);
  r.field("backend.gnss_frame_pos_sigma_m", c.backend.gnss_frame_pos_sigma_m, Range::kPositive);
  // ADR-018: one source of truth (ADR-008), deterministic mode also pins TBB to one thread.
  c.backend.single_thread = c.deterministic;

  r.field("realtime.scan_queue_depth", c.realtime.scan_queue_depth, Range::kPositive);
  r.field("realtime.imu_queue_depth", c.realtime.imu_queue_depth, Range::kPositive);
  r.field("realtime.aux_queue_depth", c.realtime.aux_queue_depth, Range::kPositive);
  r.field("realtime.max_points_per_scan", c.realtime.max_points_per_scan, Range::kPositive);
  r.field("realtime.pin_cores", c.realtime.pin_cores);
  // ADR-033 decision 6. Integer keys in [lo, hi], checked here because Range has no such bound.
  const auto bounded = [&r](const std::string& key, int& out, int lo, int hi, const char* what) {
    int v = 0;
    if (r.field(key, v)) {
      r.check(key, v >= lo && v <= hi, std::string(what) + " (got " + std::to_string(v) + ")");
      out = v;
    }
  };
  // CPU_SETSIZE (glibc) is 1024: the largest index a cpu_set_t holds is 1023.
  constexpr int kMaxCore = 1023;
  constexpr const char* kCoreRange = "must be -1 (unpinned) or a CPU index in [0, 1023]";
  bounded("realtime.frontend_core", c.realtime.frontend_core, -1, kMaxCore, kCoreRange);
  bounded("realtime.backend_core", c.realtime.backend_core, -1, kMaxCore, kCoreRange);
  bounded("realtime.loop_core", c.realtime.loop_core, -1, kMaxCore, kCoreRange);
  r.field("realtime.frontend_sched_fifo", c.realtime.frontend_sched_fifo);
  // Linux SCHED_FIFO priorities: sched_get_priority_min/max(SCHED_FIFO) = 1 / 99.
  constexpr int kMinFifo = 1;
  constexpr int kMaxFifo = 99;
  bounded("realtime.frontend_priority",
          c.realtime.frontend_priority,
          kMinFifo,
          kMaxFifo,
          "must be in [1, 99] (SCHED_FIFO)");
  // Linux nice values: [-20, 19].
  constexpr int kMinNice = -20;
  constexpr int kMaxNice = 19;
  bounded(
      "realtime.backend_nice", c.realtime.backend_nice, kMinNice, kMaxNice, "must be in [-20, 19]");
  bounded("realtime.loop_nice", c.realtime.loop_nice, kMinNice, kMaxNice, "must be in [-20, 19]");
  r.field("realtime.lock_memory", c.realtime.lock_memory);
  return c;
}

Result<std::string> read_text(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) {
    return Result<std::string>::error(path.string() + ": cannot open file");
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return Result<std::string>::ok(ss.str());
}

Result<Config> parse_impl(const std::string& default_text,
                          const std::optional<std::string>& overlay_text,
                          const std::string& default_source,
                          const std::string& overlay_source) {
  Result<YAML::Node> base = parameters(default_text, default_source);
  if (!base) {
    return Result<Config>::error(base.reason());
  }
  YAML::Node merged = YAML::Clone(base.value());
  Errors errors;
  if (overlay_text) {
    Result<YAML::Node> over = parameters(*overlay_text, overlay_source);
    if (!over) {
      return Result<Config>::error(over.reason());
    }
    merge_overlay(merged, over.value(), "", errors);
  }
  Reader reader(merged, errors);
  Config config = read_config(reader);
  reader.report_unknown();
  if (!errors.empty()) {
    return Result<Config>::error(format_errors(errors, merged));
  }
  return Result<Config>::ok(std::move(config));
}

// Parses with yaml-cpp exceptions (and any other) converted to an error Result.
Result<Config> parse_guarded(const std::string& default_text,
                             const std::optional<std::string>& overlay_text,
                             const std::string& default_source,
                             const std::string& overlay_source) {
  try {
    return parse_impl(default_text, overlay_text, default_source, overlay_source);
  } catch (const YAML::Exception& e) {
    return Result<Config>::error("YAML error: " + std::string(e.what()) + " (in " + default_source +
                                 (overlay_text ? " or " + overlay_source : std::string()) + ")");
  } catch (const std::exception& e) {
    return Result<Config>::error("config error: " + std::string(e.what()));
  } catch (...) {
    return Result<Config>::error("config error: unknown exception while parsing");
  }
}

}  // namespace

Result<Config> parse_config(const std::string& default_text,
                            const std::optional<std::string>& overlay_text) {
  return parse_guarded(default_text, overlay_text, "<default>", "<overlay>");
}

Result<Config> load_config(const std::filesystem::path& default_yaml,
                           const std::optional<std::filesystem::path>& overlay) {
  try {
    Result<std::string> base = read_text(default_yaml);
    if (!base) {
      return Result<Config>::error(base.reason());
    }
    std::optional<std::string> overlay_text;
    if (overlay) {
      Result<std::string> over = read_text(*overlay);
      if (!over) {
        return Result<Config>::error(over.reason());
      }
      overlay_text = std::move(over).value();
    }
    return parse_guarded(base.value(),
                         overlay_text,
                         default_yaml.string(),
                         overlay ? overlay->string() : std::string());
  } catch (const std::exception& e) {
    return Result<Config>::error(default_yaml.string() + ": " + e.what());
  } catch (...) {
    return Result<Config>::error(default_yaml.string() + ": unknown exception while loading");
  }
}

}  // namespace mss::pipeline
