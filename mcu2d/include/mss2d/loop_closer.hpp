#pragma once

#include <array>
#include <cstdint>

#include "mss2d/config.hpp"
#include "mss2d/occupancy_grid.hpp"
#include "mss2d/points2d.hpp"
#include "mss2d/pose2.hpp"
#include "mss2d/work_meter.hpp"

namespace mss2d {

/// A finished submap kept for loop closing: 1 bit per cell at kLoopGridDownsample times the
/// submap resolution, same frame s (origin at the grid centre). 1250 bytes at the defaults.
struct CompactSubmap {
  std::array<std::uint8_t, kLoopGridBytes> bits{};

  bool occupied(int ix, int iy, int side) const {
    const int k = iy * side + ix;
    return ((bits[static_cast<std::size_t>(k >> 3)] >> (k & 7)) & 1U) != 0U;
  }
};

/// Cell (I, J) of `out` is occupied iff any submap cell (D I + a, D J + b), a, b < D, is
/// (D = kLoopGridDownsample). The grid side must be a multiple of D (Config::validate).
void compact_submap(const OccupancyGrid& grid, CompactSubmap& out);

enum class LoopStatus : std::uint8_t {
  kAccepted = 0,
  kTooFewPoints,   ///< fewer than 16 query points
  kLowScore,       ///< no pose in the window reaches loop.min_score
  kDegenerate,     ///< the translation Hessian is too elongated (corridor): ambiguous
  kOutsideWindow,  ///< the refinement left the search window
};

struct LoopMatch {
  Pose2 T_s_l{};              ///< scan pose in the candidate submap frame
  float coarse_score = 0.0F;  ///< best lattice score, in [0, 1]
  float score = 0.0F;         ///< mean smoothed occupancy at the refined pose, in [0, 1]
  float eig_ratio = 0.0F;     ///< smallest / largest eigenvalue of the translation Hessian
  int n_points = 0;           ///< query points used
  LoopStatus status = LoopStatus::kTooFewPoints;
};

/// Verifies a loop candidate (docs/backend.md section 5): the scan is matched against a
/// CompactSubmap over a window around a guess. The bitmap is smoothed into an 8-bit
/// likelihood V (gaussian of the distance to the nearest occupied cell, sigma one cell,
/// radius two); a branch-and-bound correlative search over the (x, y, yaw) lattice finds the
/// best mean V (bound: a max-pooled V over 4 x 4 translation blocks; the acceptance
/// threshold seeds the bound), then Gauss-Newton on 1 - V refines below the lattice. About
/// 29 KB of scratch, no allocation. Single-threaded.
///
/// Resumable (docs/backend.md section 7): begin() sets up a match and each run() advances it
/// by atomic chunks (zeroing V, a smoothing or pooling row, the rotation of the query for one
/// yaw, one block bound, one translation of an expanded block, one refinement iteration, the
/// final scores) until the meter is exhausted; it returns true once result() is final. The
/// search is two nested lattice loops (yaw, then 4 x 4 translation blocks), not recursive, so
/// its cursors are a few integers. match() is begin() then run() without a limit. The map
/// passed to begin() must stay unchanged until the match is done.
class LoopMatcher {
 public:
  /// `cfg` must have passed Config::validate().
  explicit LoopMatcher(const Config& cfg);

  LoopMatch match(const CompactSubmap& map,
                  const PointCloud2d& pts_l,
                  const Pose2& T_s_l_guess,
                  float window_m,
                  float window_rad);

  /// Starts a match of the scan points `pts_l[0, n)` (LiDAR frame); at most
  /// loop.max_query_points of them are taken, by an even stride, and copied.
  void begin(const CompactSubmap& map,
             const Vec2f* pts_l,
             int n,
             const Pose2& T_s_l_guess,
             float window_m,
             float window_rad);
  /// Advances the current match; true when it is done. Work units (docs/backend.md section
  /// 7): one per query point evaluated (rotation, bound, lattice sum, refinement, score), one
  /// per cell visited when smoothing, sixteen per pooled cell, side^2 / 16 for zeroing V.
  bool run(WorkMeter& meter);
  bool done() const { return phase_ == Phase::kDone; }
  const LoopMatch& result() const { return out_; }

  int side() const { return side_; }
  float resolution() const { return res_; }

 private:
  static constexpr int kBlock = 4;  ///< translation block of the bound, cells
  static constexpr int kPoolSide = kLoopGridSide + kBlock - 1;

  enum class Phase : std::uint8_t {
    kDone = 0,
    kClear,   ///< zero V
    kSmooth,  ///< spread one bitmap row into V
    kPool,    ///< one row of the max-pooled V
    kYaw,     ///< rotate the query for yaw k_
    kBlock,   ///< bound of the block at (bi_, bj_)
    kShift,   ///< sum at the translation (i_, j_) of an expanded block
    kRefine,  ///< one Gauss-Newton iteration
    kFinish,  ///< final scores and acceptance
  };

  void smooth_row(int y);
  void pool_row(int b);
  void next_block();
  void end_of_yaw();
  void refine_iteration();
  void finish();
  int v_at(int ix, int iy) const {
    return ix >= 0 && iy >= 0 && ix < side_ && iy < side_
               ? v_[static_cast<std::size_t>(iy * side_ + ix)]
               : 0;
  }
  int pool_at(int ix, int iy) const;
  /// Bilinear V / 255 between cell centres at p_s and its gradient (1/m); false outside.
  bool sample(const Vec2f& p_s, float& v, float& dv_dx, float& dv_dy) const;
  float score_at(const Pose2& T_s_l) const;

  LoopConfig cfg_;
  int side_;
  float res_;
  float inv_res_;
  int lut_[9]{};  ///< V by squared cell distance 0..8
  std::array<std::uint8_t, kLoopGridSide * kLoopGridSide> v_{};
  std::array<std::uint8_t, kPoolSide * kPoolSide> pool_{};
  std::array<Vec2f, kMaxLoopQueryPoints> q_{};
  int n_q_ = 0;
  std::array<std::int32_t, kMaxLoopQueryPoints> cu_{};
  std::array<std::int32_t, kMaxLoopQueryPoints> cv_{};

  // State of the current match.
  Phase phase_ = Phase::kDone;
  const CompactSubmap* map_ = nullptr;
  Pose2 guess_{};
  float window_m_ = 0.0F;
  float window_rad_ = 0.0F;
  LoopMatch out_{};
  int row_ = 0;  ///< smoothing or pooling row
  // Branch and bound: lattice half widths, cursors and the best sum so far (V units).
  int w_cells_ = 0;
  int n_ang_ = 0;
  int k_ = 0;
  int bi_ = 0;
  int bj_ = 0;
  int i_ = 0;
  int j_ = 0;
  int best_ = 0;
  bool found_ = false;
  int best_d2_ = 0;
  int best_i_ = 0;
  int best_j_ = 0;
  int best_k_ = 0;
  // Refinement.
  int it_ = 0;
  Pose2 T_{};
  Pose2 prev_T_{};
  float prev_cost_ = 0.0F;
  Vec3f delta_{};
  Mat3f h_last_{};
};

}  // namespace mss2d
