#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

#include "mss/backend/config.hpp"
#include "mss/common/result.hpp"
#include "mss/common/types.hpp"
#include "mss/degeneracy/config.hpp"
#include "mss/gnss/config.hpp"
#include "mss/imu/config.hpp"
#include "mss/loop/config.hpp"
#include "mss/map/config.hpp"
#include "mss/odom/config.hpp"
#include "mss/preprocess/config.hpp"
#include "mss/scan_match/config.hpp"

namespace mss::pipeline {

// YAML: frames.*  Extrinsics are given as translation_m + quaternion_wxyz (Hamilton order).
struct FramesConfig {
  std::string world;                          // frame id of w
  std::string body;                           // frame id of b (= IMU)
  std::string lidar;                          // frame id of l
  std::string gnss;                           // frame id of g (antenna)
  common::Pose T_b_l;                         // LiDAR in body
  common::Pose T_b_o;                         // wheel-odometry frame o in body
  common::Vec3 p_b_g = common::Vec3::Zero();  // m, GNSS lever arm in body (YAML: p_b_g_m)
};

// YAML: realtime.*  Bounded queues (ADR-005) and thread scheduling (ADR-033 decision 6). The
// scheduling keys default to "leave the threads as the OS made them". They are applied by
// Estimator::apply_frontend_realtime() (front-end: the caller's thread) and by the backend and
// loop threads when they start. Linux only: elsewhere, or without the privilege, each requested
// setting logs a warning and is counted (Estimator::Stats::n_realtime_failures), never fatal.
struct RealtimeConfig {
  int scan_queue_depth = 0;             // scans (> 0)
  int imu_queue_depth = 0;              // samples (> 0)
  int aux_queue_depth = 0;              // GNSS / wheel messages (> 0)
  std::size_t max_points_per_scan = 0;  // ScanFrame capacity reserved once (> 0)
  bool pin_cores = false;               // pin each estimator thread to its core below
  int frontend_core = -1;               // CPU index in [0, 1023], -1 = leave unpinned
  int backend_core = -1;                // CPU index in [0, 1023], -1 = leave unpinned
  int loop_core = -1;                   // CPU index in [0, 1023], -1 = leave unpinned
  bool frontend_sched_fifo = false;     // SCHED_FIFO on the front-end thread
  int frontend_priority = 1;            // SCHED_FIFO priority in [1, 99]
  int backend_nice = 0;                 // nice of the backend thread in [-20, 19], 0 = unchanged
  int loop_nice = 0;                    // nice of the loop thread in [-20, 19], 0 = unchanged
  bool lock_memory = false;             // mlockall(MCL_CURRENT | MCL_FUTURE), with the front-end
};

// YAML: lidar.*
struct LidarConfig {
  double range_sigma_m = 0.0;  // m, range noise sigma
};

// YAML: map_export.*  Global map export (Estimator::export_map, ADR-016 amendment 2026-10-29).
struct MapExportConfig {
  // m, edge of the centroid voxel grid applied to the exported points. 0 = off: no extra
  // downsampling, every stored keyframe point (already at map.keyframe_voxel_m). Otherwise
  // >= 0.001 (1 mm): a smaller edge overflows the int64 voxel index.
  double voxel_m = 0.0;
};

// Validated contents of mss_node.ros__parameters (config/default.yaml + optional overlay).
struct Config {
  bool deterministic = false;
  std::uint64_t random_seed = 0;
  FramesConfig frames;
  imu::ImuConfig imu;
  LidarConfig lidar;
  gnss::GnssConfig gnss;
  odom::WheelOdomConfig wheel_odom;
  preprocess::PreprocessConfig preprocess;
  map::MapConfig map;
  MapExportConfig map_export;
  scan_match::ScanMatchConfig scan_match;
  degeneracy::DegeneracyConfig degeneracy;
  loop::LoopConfig loop_closure;
  backend::BackendConfig backend;
  RealtimeConfig realtime;
};

// Loads `mss_node.ros__parameters` from `default_yaml`, deep-merges `overlay` on top (overlay
// wins; a key absent from the default is an error; a mapping only replaces a mapping and a
// scalar only a scalar, except that a null default takes anything), then validates every field.
// Keys ending in `_deg` are converted to the matching `_rad` field. Never throws: on failure the
// reason lists every problem, one line per problem, as `<dotted.key>: <reason>`.
common::Result<Config> load_config(
    const std::filesystem::path& default_yaml,
    const std::optional<std::filesystem::path>& overlay = std::nullopt);

// Same as load_config, from YAML text (for tests and callers that already hold the text).
common::Result<Config> parse_config(const std::string& default_text,
                                    const std::optional<std::string>& overlay_text = std::nullopt);

}  // namespace mss::pipeline
