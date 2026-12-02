#pragma once

#include <array>
#include <cstdint>

#include "mss2d/config.hpp"
#include "mss2d/frontend.hpp"
#include "mss2d/loop_closer.hpp"
#include "mss2d/pose_graph.hpp"
#include "mss2d/work_meter.hpp"

namespace mss2d {

struct BackendStats {
  std::uint32_t n_nodes = 0;
  std::uint32_t n_dropped_nodes = 0;  ///< finished submaps not added: graph full
  std::uint32_t n_refused_queue = 0;  ///< finished submaps not added: queue full
  std::uint32_t n_candidates = 0;     ///< loop candidates verified
  std::uint32_t n_loops = 0;          ///< loop edges kept after the post-solve check
  std::uint32_t n_rejected_score = 0;
  std::uint32_t n_rejected_degenerate = 0;
  std::uint32_t n_rejected_window = 0;
  std::uint32_t n_rejected_chi2 = 0;      ///< dropped after the solve
  std::uint32_t n_rejected_capacity = 0;  ///< edge buffer or factor envelope full
  std::uint32_t n_solves = 0;
  // Time slicing (docs/backend.md section 7).
  std::uint32_t n_scans = 0;          ///< intake() calls with a front-end pose
  std::uint32_t max_queue_depth = 0;  ///< finished submaps held at once
  std::uint32_t n_corrections = 0;    ///< corrections handed to the front end
  /// Scans between the intake of a submap and the correction its loops produced.
  std::uint32_t max_correction_latency_scans = 0;
  std::uint64_t sum_correction_latency_scans = 0;
  std::uint32_t n_slices = 0;  ///< run_slice() calls that did work
  std::int64_t work_units = 0;
  std::int64_t max_slice_units = 0;
};

/// Pose-graph backend (docs/backend.md): one node per finished submap, odometry edges
/// between consecutive submap origins with an information matrix from the travelled path
/// and the matcher's degeneracy flags, loop edges from LoopMatcher, a Levenberg-Marquardt
/// solve after new loops, and the correction handed back to the front end.
///
/// Time-sliced for a superloop (section 7). After every FrontEnd::on_scan(), call intake():
/// it tracks the travelled path and, when a submap finished, keeps its bitmap and the query
/// scan in a queue of kBackendQueueSize (refused and counted when full); it never verifies
/// or solves. Then run_slice() with a budget advances a resumable state machine (add a node,
/// select candidates, verify each in chunks, solve in chunks, correct the front end) and
/// returns. Both run between scans of the main loop, so a correction always reaches the
/// front end at a scan boundary. on_scan_done() is intake() plus an unlimited slice: the
/// run-to-completion backend. No allocation; about 340 KB at the defaults (compact maps
/// 160 KB, solver 130 KB), give it static storage. Single-threaded.
class Backend {
 public:
  /// Work units (section 7) of the backend's own steps.
  static constexpr int kNodeUnits = 64;          ///< add a node and its odometry edge
  static constexpr int kSelectUnitsPerNode = 4;  ///< candidate search, per older node
  static constexpr int kStepUnits = 16;          ///< a state change, a candidate set-up

  /// `cfg` must have passed Config::validate().
  explicit Backend(const Config& cfg);

  /// Scan boundary: call after every FrontEnd::on_scan(). Cost: O(1), plus once per
  /// finished submap one pass over its grid and a copy of the query points.
  void intake(FrontEnd& fe);
  /// Advances the backend by about `budget` (overrun: at most one atomic chunk, section 7)
  /// and returns the work units spent. Call between front-end scans only.
  std::int64_t run_slice(FrontEnd& fe, const SliceBudget& budget);
  /// intake() and run_slice() without a limit.
  void on_scan_done(FrontEnd& fe);
  /// Nothing queued or in progress.
  bool idle() const { return n_queued_ == 0; }
  /// Finished submaps held, the one in progress included.
  int queued() const { return n_queued_; }

  const PoseGraph& graph() const { return graph_; }
  const BackendStats& stats() const { return stats_; }
  /// Node of submap `id`, or -1.
  int node_of_submap(std::uint32_t id) const;
  /// Report of the last solve.
  const SolveReport& last_solve() const { return last_solve_; }

 private:
  struct Started {
    std::uint32_t id = 0;
    double path_m = 0.0;  ///< cumulative path when the submap started
    double deg[3]{0, 0, 0};
  };

  /// A finished submap waiting for (or in) processing. Its bitmap is already in maps_[node].
  struct Pending {
    std::uint32_t id = 0;
    int node = 0;            ///< graph index it gets
    std::uint32_t scan = 0;  ///< stats_.n_scans at intake
    Pose2 origin{};          ///< submap origin in the front-end frame (kept current by corrections)
    Pose2 T_s_l{};           ///< query scan in the submap frame
    double path_start_m = 0.0;  ///< path and degenerate travel when the submap started
    double deg_start[3]{0, 0, 0};
    double path_m = 0.0;  ///< path at intake
    int n_q = 0;
    std::array<Vec2f, kMaxLoopQueryPoints> q{};  ///< query points, LiDAR frame
  };

  enum class State : std::uint8_t {
    kIdle = 0,
    kAddNode,  ///< node and odometry edge of the queue head
    kSelect,   ///< loop candidates
    kVerify,   ///< set up the next candidate, or start the solve
    kMatch,    ///< resumable LoopMatcher
    kSolve,    ///< resumable LM
    kResolve,  ///< again, after the chi2 check dropped a loop
    kCorrect,  ///< hand the correction to the front end
  };

  void run_state(FrontEnd& fe, WorkMeter& meter);
  void add_node(const Pending& p);
  void select_candidates(const Pending& p);
  void verify_next(WorkMeter& meter);
  void on_match_done();
  void after_solve(WorkMeter& meter);
  void correct(FrontEnd& fe);
  void pop();
  Pending& head() { return queue_[static_cast<std::size_t>(q_head_)]; }
  Info3 odometry_info(int i, double path_m, const double deg[3], float dyaw, float yaw_j) const;

  Config cfg_;
  PoseGraph graph_;
  LoopMatcher matcher_;
  std::array<CompactSubmap, kMaxGraphNodes> maps_{};
  std::array<std::uint32_t, kMaxGraphNodes> node_submap_{};
  std::array<double, kMaxGraphNodes> node_path_{};
  std::array<std::array<double, 3>, kMaxGraphNodes> node_deg_{};
  std::array<Started, kSubmapPoolSize> started_{};  ///< ring of recent submap starts
  int n_started_ = 0;

  // Intake.
  bool have_prev_ = false;
  Pose2 prev_T_w_b_{};
  double path_m_ = 0.0;     ///< cumulative body path (front-end poses)
  double deg_[3]{0, 0, 0};  ///< cumulative path-weighted degenerate projector (m)
  std::uint32_t seen_started_ = 0;
  std::uint32_t seen_finished_ = 0;
  int next_node_ = 0;  ///< graph index of the next submap taken in
  std::array<Pending, kBackendQueueSize> queue_{};
  int q_head_ = 0;
  int n_queued_ = 0;

  // Processing of the queue head.
  State state_ = State::kIdle;
  Pose2 last_origin_fe_{};  ///< origin of the newest node in the front-end frame
  int j_ = 0;               ///< its node
  Pose2d q_w_{};            ///< query scan in the graph
  std::array<int, kMaxLoopCandidates> cand_{};
  int n_cand_ = 0;
  int c_ = 0;  ///< candidate being verified
  std::array<int, kMaxLoopCandidates> added_{};
  int n_added_ = 0;

  BackendStats stats_{};
  SolveReport last_solve_{};
};

}  // namespace mss2d
