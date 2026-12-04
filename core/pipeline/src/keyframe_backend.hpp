#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "mss/backend/graph.hpp"
#include "mss/common/result.hpp"
#include "mss/common/scan_frame.hpp"
#include "mss/common/span.hpp"
#include "mss/common/timestamp.hpp"
#include "mss/common/types.hpp"
#include "mss/gnss/gnss.hpp"
#include "mss/loop/loop_detector.hpp"
#include "mss/loop/loop_selector.hpp"
#include "mss/pipeline/config.hpp"
#include "mss/pipeline/graph_snapshot.hpp"
#include "mss/pipeline/map_export.hpp"
#include "mss/pipeline/spsc_queue.hpp"

#include "gnss_fusion.hpp"
#include "keyframe_policy.hpp"
#include "keyframe_store.hpp"
#include "latency_recorder.hpp"
#include "map_publisher.hpp"

namespace mss::pipeline::detail {

class CoreObserver;
struct CoreTestHooks;

/// ADR-030 kernel-release rule (review B-1), on what the pipeline knows of a loop when it enters
/// the graph: its keyframes, their positions on the graph at that time (m, w), the correction it
/// asks of the graph (|p(Z) - p(T_w_bi^-1 T_w_bj)|, m) and the distance travelled from i to j
/// (sum of the keyframe steps, m).
struct ReleaseEvidence {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  common::KeyId i = 0;
  common::KeyId j = 0;
  common::Vec3 p_i = common::Vec3::Zero();
  common::Vec3 p_j = common::Vec3::Zero();
  double asked_m = 0.0;
  double path_m = 0.0;
};
/// The correction is plausible as drift: asked_m <= kernel_release_drift_ratio * path_m.
bool release_plausible(const ReleaseEvidence& a, const loop::LoopConfig& c);
/// a and b are partners: both plausible, i and j each within kernel_release_window_keyframes,
/// and candidates and queries each at least kernel_release_min_separation_m apart (two places:
/// one look-alike seen from nearby queries gives loops whose candidates are close together).
/// Tests: LoopKernelRelease.PartnerRule*.
bool release_partners(const ReleaseEvidence& a,
                      const ReleaseEvidence& b,
                      const loop::LoopConfig& c);

/// ADR-031 loop listing of KeyframeBackend::graph_snapshot(): appends loop (i, j) with `state` to
/// `out` unless (i, j) is already listed; returns whether it was appended. The snapshot lists the
/// loops in the graph first, then the PCM-removed ones, so a loop that was removed and later
/// re-added appears once, with its current state. Times are not set here.
/// Tests: PipelineInternals.GraphLoopListedOnceWithItsCurrentState.
bool add_graph_loop(common::KeyId i, common::KeyId j, LoopState state, std::vector<GraphLoop>& out);

/// One keyframe from the front-end to the backend (ADR-033): the new keyframe's initial guess and
/// every non-GNSS factor that ends at it, in the order the backend adds them to the graph. The
/// backend adds the GNSS factors itself (pipeline.md section 5, ADR-022): it collects the fixes
/// queued for the keyframe, shifted to the front-end pose `x0.T_w_b`. `cloud_l` points into a
/// front-end buffer that stays valid for the KeyframeBackend::add_keyframe call.
struct KeyframeMsg {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  common::Timestamp t{};
  common::NavState x0;  ///< initial guess of the new keyframe (x0.t == t), the front-end state
  /// Keyframe 0: priors only (no IMU, LiDAR, wheel or GNSS factor), optional gravity factor.
  bool first = false;
  /// Keyframe 0, ADR-020: the static-gravity factor (mean specific force in b, covariance).
  bool add_static_gravity = false;
  common::Vec3 gravity_f_b = common::Vec3::Zero();
  common::Mat3 gravity_cov = common::Mat3::Zero();
  /// Keyframe 0, ADR-022 (gnss.attach_prealign_fixes): the pre-initialisation fixes with
  /// prealign_static_from <= t <= this keyframe's t are at rest at keyframe 0 when
  /// `prealign_static_ok` (keyframe 0 is the IMU initialisation scan and the wheels did not move
  /// in its window); GnssFusion::on_first_keyframe.
  common::Timestamp prealign_static_from{};
  bool prealign_static_ok = false;
  /// Keyframe j > 0: the previous keyframe i and the IMU, LiDAR (pipeline.md section 4) and wheel
  /// factors i -> j.
  common::KeyId i = 0;
  common::PreintegratedDelta imu_delta;
  common::Pose T_bi_bj;
  common::PoseCovariance lidar_cov = common::PoseCovariance::Zero();
  bool has_degeneracy = false;  ///< degeneracy.enabled: lidar_degeneracy_b is set
  common::DegeneracyReport lidar_degeneracy_b;
  bool has_odom = false;  ///< wheel_odom.enabled and the delta passed the time check
  common::OdomDelta odom;
  /// The keyframe cloud in l for the store (ADR-016) and the loop search.
  const common::ScanFrame* cloud_l = nullptr;
};

/// One GNSS fix from the front-end to the backend (ADR-033, pipeline.md section 5). Sent only
/// with gnss.enabled. Before keyframe 0 (`preinit`) the front-end has no pose: only `m` is set and
/// the fix goes to the ADR-022 buffer (gnss.attach_prealign_fixes; ignored otherwise). After it,
/// the front-end has deferred the fix until the IMU covers m.t and predicted the body pose there.
struct GnssFixMsg {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  common::GnssMeasurement m;
  bool preinit = false;  ///< received before keyframe 0: the fields below are not set
  common::Pose T_w_b;    ///< front-end body pose predicted at m.t
  /// [rho, phi] covariance of T_w_b: the covariance of the latest published estimate.
  common::PoseCovariance P_w_b = common::PoseCovariance::Zero();
  /// The track-yaw aligner's front-end readings at the fix (ADR-023: wheel odometer, gap bounds,
  /// heading variation, travel-unobserved scans, fix time).
  gnss::TrackYawReadings readings;
};

/// What the backend returns for one keyframe (ADR-033): the id the graph gave it, the estimate
/// after its optimize() and, when an accepted loop changed the graph (ADR-026), the estimate
/// after the loop updates. The front-end applies them in that order.
/// `loop_only` (ADR-033 decision 9, only when the backend thread stops): no new keyframe; the
/// loop searches still in flight changed the graph after the last keyframe `id` was handled.
/// `opt.state` is then the state of keyframe `id` the front-end took from the earlier updates,
/// `loop_opt` its state after the loops, and the front-end applies T_corr between the two.
struct BackendUpdate {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  common::KeyId id = 0;
  bool optimised = false;  ///< optimize() after the keyframe succeeded: `opt` is set
  common::Estimate opt;
  bool loop_added = false;  ///< an accepted loop changed the graph: `loop_opt` is set
  common::Estimate loop_opt;
  bool loop_only = false;
};

/// ADR-033 loop thread: loop searches in flight at once (compile-time, no allocation after
/// start-up). One runs while the next waits; a keyframe that finds both taken sends none
/// (BackendCounters::n_loop_requests_dropped).
constexpr std::size_t kLoopSlots = 2;

/// One loop search handed to the loop thread (ADR-033 decision 9): the views of the stored
/// keyframes at the graph poses after keyframe `j` was optimised (store order, the query last;
/// the clouds point into the KeyframeStore, leased while the search is in flight) and, once the
/// loop thread ran it, the result. Ownership moves with the slot index: the backend owns a free
/// slot and fills it; the loop thread owns it from the push of its index on LoopChannel::requests
/// until it pushes the index on LoopChannel::results (the queues' release/acquire order the
/// hand-over); then the backend again, which applies the result and frees the slot.
struct LoopSlot {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  std::vector<loop::KeyframeView> views;  // reserved map.max_keyframes
  common::KeyId j = 0;
  common::Timestamp t{};
  std::chrono::steady_clock::time_point t_keyframe;  // wall time the backend got keyframe j
  loop::LoopResult result;
  std::string rel_error;  // graph_covariance_gate: why the last marginal failed (kNoMarginal)
};

/// The state shared between the backend thread and the loop thread (ADR-033 decision 9). Each
/// queue has one producer and one consumer; `results` never fills (one entry per slot). The loop
/// thread waits on `wake` (notified by the backend after each request, timed wait as a fallback).
struct LoopChannel {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit LoopChannel(std::size_t max_keyframes) {
    for (LoopSlot& s : slots) {
      s.views.reserve(max_keyframes);
    }
  }
  std::array<LoopSlot, kLoopSlots> slots;
  SpscQueue<std::size_t, kLoopSlots> requests;  // backend -> loop thread
  SpscQueue<std::size_t, kLoopSlots> results;   // loop thread -> backend
  std::mutex wake_mutex;
  std::condition_variable wake;
  std::atomic<bool> stop{false};
  std::uint64_t n_searched = 0;  // loop thread only: searches run (test hook argument)
};

/// Counters of KeyframeBackend, all since construction (merged into CoreCounters).
struct BackendCounters {
  std::uint64_t n_backend_failures = 0;
  std::uint64_t n_gravity_factor_removed = 0;
  std::uint64_t n_gravity_factor_unchecked = 0;
  std::uint64_t n_loop_searches = 0;
  std::uint64_t n_loops_accepted = 0;
  std::uint64_t n_loops_rejected = 0;
  std::uint64_t n_loops_pcm_rejected = 0;
  std::uint64_t n_loops_removed = 0;
  std::uint64_t n_loops_no_marginal = 0;
  std::uint64_t n_loops_released = 0;
  // GNSS fusion (see CoreCounters and Estimator::Stats).
  std::uint64_t n_gnss_factors = 0;
  std::uint64_t n_gnss_rejected = 0;
  std::uint64_t n_gnss_realign = 0;
  std::uint64_t n_gnss_wheel_mismatch = 0;
  std::uint64_t n_gnss_frontend_wheel_disagree = 0;
  std::uint64_t n_gnss_prealign_attached = 0;
  std::uint64_t n_gnss_prealign_static = 0;
  std::uint64_t n_gnss_prealign_dropped = 0;
  std::uint64_t n_gnss_prealign_not_static = 0;
  std::uint64_t n_gnss_prealign_rejected = 0;
  // Front-end map (ADR-016, ADR-033; see CoreCounters).
  std::uint64_t n_map_rebuilds = 0;
  std::uint64_t n_map_spacing_replaced_cleared = 0;
  std::uint64_t n_map_publish_skipped = 0;  ///< MapPublisher: no free buffer, update dropped
  std::uint64_t n_map_full_copies = 0;      ///< MapPublisher: buffer copied instead of replayed
  // ADR-033 loop thread: keyframes whose search was not sent (every loop slot in flight); and the
  // wall time from a keyframe reaching the backend to a loop of its search entering the graph
  // (sequential path too, where the search runs inside that keyframe's add_keyframe).
  std::uint64_t n_loop_requests_dropped = 0;
  std::uint64_t n_loop_latency_samples = 0;
  double loop_latency_ms_sum = 0.0;
  double loop_latency_ms_max = 0.0;
};

/// Pose covariance of the keyframe-0 prior ([rho, phi], backend.prior_*_sigma): the covariance of
/// keyframe 0 when its optimize() fails (stub build).
common::PoseCovariance prior_pose_cov(const backend::BackendConfig& b);

/// The keyframe backend of the estimator (ADR-033): factor graph, keyframe store, loop detection
/// and PCM, the GNSS fusion (gates, w->e alignment, fixes waiting for their keyframe, ADR-022
/// pre-alignment fixes) and the front-end map: the backend is the only writer of the VoxelMap
/// (keyframe inserts, ADR-016 rebuilds, the prunes the front-end asks for) and publishes it as an
/// immutable snapshot (MapPublisher) that the front-end acquire_map()s. The front-end
/// (EstimatorCore) talks to it only through KeyframeMsg, GnssFixMsg and prune_map() in,
/// BackendUpdate and the map snapshot out, and the read queries below. Internal to the pipeline.
/// One thread at a time: the estimator thread on the sequential path, the backend thread while it
/// runs (ADR-033; visit_map() and graph_snapshot() then under BackendChannel::backend_mutex).
/// acquire_map() from any thread. With a LoopChannel (decision 9) the loop thread calls only
/// run_loop_search() (the loop detector and the slot it holds) and relative_pose_cov() (under
/// backend_mutex).
class KeyframeBackend {
 public:
  /// Builds the graph, store and loop modules from the validated `cfg`. `hooks` (nullptr in
  /// production) must outlive the backend. Throws as the module constructors.
  KeyframeBackend(const Config& cfg, const CoreTestHooks* hooks);
  ~KeyframeBackend();
  KeyframeBackend(const KeyframeBackend&) = delete;
  KeyframeBackend& operator=(const KeyframeBackend&) = delete;

  /// Adds the keyframe and its factors, optimises, runs the ADR-020 gravity check, stores the
  /// cloud and (loop_closure.enabled, optimised, keyframe j > 0) runs the loop search (with a
  /// LoopChannel: applies the returned searches, then hands this one to the loop thread).
  /// With gnss.enabled and j > 0 it first collects the keyframe's GNSS factors (ADR-022
  /// pre-alignment fixes, then the queued ones) at the front-end pose msg.x0.T_w_b. Afterwards it
  /// gives GnssFusion the keyframe's reference pose (ADR-022): the state the front-end continues
  /// from (the optimised one, then the one after an accepted loop; msg.x0 when optimize() failed
  /// or with CoreTestHooks::frontend_keeps_own_state). Last, it inserts msg.cloud_l into the map
  /// at the keyframe's reference pose before any loop update (the state the front-end continues
  /// from after optimize()), runs the ADR-016 rebuild check (j > 0, optimised; forced by an
  /// accepted loop) and publishes the map. Its wall time goes to keyframe_latency().
  BackendUpdate add_keyframe(const KeyframeMsg& msg);
  /// Wall time (ms) of each add_keyframe() (ADR-033 decision 7; on the sequential path it includes
  /// the loop search, on the backend thread it does not) and of each loop search (LoopDetector::
  /// detect, on whichever thread runs it). Readable from any thread (LatencyRecorder).
  [[nodiscard]] const LatencyRecorder& keyframe_latency() const { return keyframe_ms_; }
  [[nodiscard]] const LatencyRecorder& loop_search_latency() const { return loop_search_ms_; }
  /// VoxelMap::prune around the front-end body position p_w_b (map.prune_period_s, decided by
  /// the front-end), then publishes the map. No allocation.
  void prune_map(const common::Vec3& p_w_b);
  /// ADR-033 backend thread: with `defer`, add_keyframe() prepares the map update but does not
  /// publish it; the caller sends the keyframe's BackendUpdate first, then calls
  /// publish_deferred_map(), so a snapshot that holds a keyframe never precedes its update.
  /// Off (the default): add_keyframe() publishes, as in the sequential pipeline.
  void set_defer_publish(bool defer) { defer_publish_ = defer; }
  /// Publishes the update add_keyframe() prepared under set_defer_publish(true) (nothing when
  /// there is none). No allocation.
  void publish_deferred_map();
  /// Any thread. The latest published map; hold the Ref while reading it.
  [[nodiscard]] MapRef acquire_map() const { return map_.acquire(); }
  /// One GNSS fix (gnss.enabled): gates, aligns and queues it for the next keyframe
  /// (GnssFusion::on_fix), or, when `preinit`, keeps it for keyframe 0
  /// (GnssFusion::on_preinit_fix). Fires CoreObserver::on_track_readings, on_alignment and
  /// on_fix_accepted. No allocation.
  void on_gnss_fix(const GnssFixMsg& msg);

  /// ADR-033 decision 9, called while no backend thread runs: with a channel, add_keyframe()
  /// no longer searches for loops itself. It first applies the results the loop thread returned
  /// (PCM, loop factor, optimize, as the sequential search does after detect()), then hands the
  /// search of the new keyframe to the loop thread in a free LoopSlot (none free: counted in
  /// n_loop_requests_dropped). nullptr: the sequential search (the default).
  void set_loop_channel(LoopChannel* chan) { loop_chan_ = chan; }
  /// Loop searches handed to the loop thread whose result was not applied yet.
  [[nodiscard]] std::size_t loop_searches_in_flight() const;
  /// ADR-033 backend thread, at stop once every search in flight has returned
  /// (LoopChannel::results holds loop_searches_in_flight() entries): applies them. When a loop
  /// changed the graph it rebuilds the map (published by publish_deferred_map() under
  /// set_defer_publish) and, when the front-end took the backend state of the last keyframe,
  /// returns true with the `loop_only` update for the front-end in `u`.
  bool finish_loop_searches(BackendUpdate& u);
  /// The loop thread's work (ADR-033 decision 9), the only KeyframeBackend method it calls:
  /// LoopDetector::detect (or the test hook) of the query slot.views.back() against slot.views,
  /// with the correction gate from `rel` (loop_closure.graph_covariance_gate), into slot.result.
  /// Touches only the loop detector and the slot.
  void run_loop_search(LoopSlot& slot, const loop::RelativeCovarianceSource* rel);
  /// The graph's relative marginal of keyframes i and j (backend::Graph::relative_pose_cov).
  [[nodiscard]] common::Result<common::PoseCovariance> relative_pose_cov(common::KeyId i,
                                                                         common::KeyId j) const {
    return graph_.relative_pose_cov(i, j);
  }

  /// Optimised state of keyframe `k` (backend::Graph::keyframe_state).
  [[nodiscard]] common::Result<common::NavState> keyframe_state(common::KeyId k) const {
    return graph_.keyframe_state(k);
  }
  /// Stored cloud of keyframe `k` in l, or nullptr when evicted or never added.
  [[nodiscard]] const common::ScanFrame* keyframe_cloud(common::KeyId k) const {
    const KeyframeEntry* e = store_.find(k);
    return e != nullptr ? &e->cloud_l : nullptr;
  }
  [[nodiscard]] const BackendCounters& counters() const { return counters_; }
  /// Global map export (Estimator::visit_map): calls `visit` for every keyframe in the store,
  /// oldest first, at T_w_b(k) * T_b_l with T_w_b(k) = graph_.keyframe_state(k) now; entries
  /// without a backend estimate are skipped and counted (n_no_pose). Reads only; allocates
  /// nothing itself.
  MapExportInfo visit_map(const MapKeyframeVisitor& visit) const;
  /// Graph snapshot (Estimator::graph_snapshot, ADR-031): clears `out`, then lists every
  /// keyframe graph_.keyframe_state() has an estimate for and every loop that entered the graph
  /// (graph_loops_ with PCM, plain_loops_ without; then removed_loops_). Returns the number of
  /// keyframes the graph knows (estimated or not). Reads only; allocates only when `out` grows.
  std::size_t graph_snapshot(GraphSnapshot& out) const;

 private:
  // add_keyframe() without the timing.
  BackendUpdate add_keyframe_impl(const KeyframeMsg& msg);
  // ADR-026: loop search for keyframe j (at t, already optimised and in the store). On an
  // accepted loop: loop factor, optimize() (+ loop_closure.isam_extra_updates), the estimate in
  // `loop_opt`; returns true.
  bool try_loop_closure(common::KeyId j,
                        common::Timestamp t,
                        std::chrono::steady_clock::time_point t_keyframe,
                        common::Estimate& loop_opt);
  // Views of the stored keyframes at the graph poses into `out` (cleared); false when the last
  // one is not keyframe j (nothing to search with).
  bool build_loop_views(common::KeyId j, std::vector<loop::KeyframeView>& out) const;
  // LoopDetector::detect, or the loop_inject test hook, of views.back() against `views`.
  loop::LoopResult detect_loop(common::Span<const loop::KeyframeView> views,
                               const loop::RelativeCovarianceSource* rel);
  // Everything after detect() for the search of keyframe j at t over `views`: observer, log,
  // counters, PCM, loop factor, optimize (try_loop_closure's second half). `rel_error`: why
  // the last marginal failed. Returns true with `loop_opt` when the graph changed.
  bool apply_loop_result(common::KeyId j,
                         common::Timestamp t,
                         const loop::LoopResult& r,
                         const std::string& rel_error,
                         common::Span<const loop::KeyframeView> views,
                         std::chrono::steady_clock::time_point t_keyframe,
                         common::Estimate& loop_opt);
  // ADR-033 decision 9 at keyframe j: applies the returned results, then sends j's search.
  bool loop_step_threaded(common::KeyId j,
                          common::Timestamp t,
                          std::chrono::steady_clock::time_point t_keyframe,
                          common::Estimate& loop_opt);
  // Applies the results the loop thread returned so far, in order, and frees their slots.
  bool apply_returned_loops(common::Estimate& loop_opt);
  // The oldest keyframe id a search in flight may read (kNoLease when none).
  [[nodiscard]] common::KeyId loop_lease_from() const;
  common::Result<common::Estimate> drop_pending_loops_for_test();
  // ADR-030 (with PCM): adds the loops of graph_loops_ not yet in the graph and re-adds those
  // whose kernel state changed (loop_closure.kernel_release: no kernel when a partner loop is
  // within the window). Returns true when a loop already in the graph changed its kernel.
  bool apply_loop_kernels();
  // ADR-030: the release evidence of a loop entering the graph, from loop_views_ (the graph
  // poses of this search).
  ReleaseEvidence release_evidence(const common::LoopConstraint& lc) const;
  // ADR-020 consistency check of the gravity factor after keyframe `j` was optimised.
  void check_gravity_factor(common::KeyId j);
  void log_backend_failure(const std::string& reason);
  // GNSS factors of keyframe j > 0 at t, front-end pose T_w_bj (pipeline.md section 5): the
  // ADR-022 pre-alignment fixes into prealign_factors_, then the queued fixes into gnss_out_[0, n);
  // returns n. Counts them (n_gnss_factors) and reports each (CoreObserver::on_gnss_factor).
  std::size_t collect_gnss(common::KeyId j, common::Timestamp t, const common::Pose& T_w_bj);
  void sync_prealign_counters();
  // Map update of keyframe j (add_keyframe): inserts `cloud_l` (may be nullptr) at T_w_bj and
  // the window entry, then the rebuild check when `check_rebuild`; publishes.
  void update_map(common::KeyId j,
                  const common::ScanFrame* cloud_l,
                  const common::Pose& T_w_bj,
                  bool check_rebuild,
                  bool force_rebuild);
  // ADR-016 rebuild into the update in progress: when `force`, or when the oldest window
  // keyframe's graph pose moved from the one it was inserted at, clears the map and re-inserts
  // the window at the graph poses.
  void maybe_rebuild_map(bool force);
  // After a dropped update (MapPublisher::lost_update): rebuild the map from the window.
  void repair_map();
  void sync_map_counters();

  Config cfg_;
  common::Pose T_b_l_;
  backend::Graph graph_;
  KeyframeStore store_;
  // The front-end map (ADR-016 cache of the last window_keyframes keyframes), written only here
  // and published as snapshots (ADR-033); replays its clouds from store_ (declared before it).
  MapPublisher map_;
  MapWindow window_;
  std::size_t map_dropped_ = 0;  // VoxelMap::num_dropped() last logged
  loop::LoopDetector loop_;
  loop::LoopSelector selector_;  // ADR-028: PCM over the verified loops (pcm_enabled)
  std::vector<loop::KeyframeView> loop_views_;  // reserved map.max_keyframes when enabled
  // The views of the search whose result apply_loop_result() handles (loop_views_, or a slot's).
  common::Span<const loop::KeyframeView> cur_views_;
  // ADR-033 decision 9 (set_loop_channel): the loop thread's channel, which slots it holds, and
  // the first query id whose result still counts (results of searches sent before an accepted or
  // ambiguous loop set loop_skip_ are dropped, as the sequential path would not have run them).
  LoopChannel* loop_chan_ = nullptr;
  std::array<bool, kLoopSlots> loop_slot_busy_{};
  common::KeyId loop_results_from_ = 0;
  // The state of the newest keyframe the front-end takes from the updates sent so far (ADR-033 4);
  // `last_sent_ok_` false when it keeps its own (optimize() failed, or the test seam).
  common::NavState last_sent_state_;
  bool last_sent_ok_ = false;
  // Test-only (CoreTestHooks::loop_search_without_estimate): the front-end pose x0 of every
  // keyframe by id, the loop view pose of a keyframe the graph has no estimate for.
  std::vector<common::Pose> test_x0_;
  // ADR-030: the loop factors PCM put in the graph (selected, or frozen when they left PCM) and
  // whether each one is in the graph without the kernel. Owner: this class, estimator thread.
  struct PcmLoop {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    common::LoopConstraint lc;
    ReleaseEvidence ev;
    bool added = false;     // add_loop_factor called (it may still be pending)
    bool released = false;  // added with LoopKernel::kNone
    bool pending = false;   // (re-)added in the update being prepared
  };
  // Reserved 2 * pcm_max_loops when enabled; it can grow past that (frozen loops stay in the
  // graph), one allocation per growth, per accepted loop, off the hot path (review M-17). The
  // partner scan is O(n^2) per graph change.
  std::vector<PcmLoop> graph_loops_;
  // ADR-031 bookkeeping for graph_snapshot() only (never read by the estimation): the loops added
  // without PCM, in order (shown while Graph::has_loop_factor holds them), and the loops PCM
  // removed from the graph, in removal order. One allocation per growth, per accepted or removed
  // loop, off the hot path. Owner: this class, estimator thread.
  std::vector<std::pair<common::KeyId, common::KeyId>> plain_loops_;
  std::vector<std::pair<common::KeyId, common::KeyId>> removed_loops_;
  // GNSS fusion (pipeline.md section 5, ADR-022, ADR-023). Owner: this class, estimator thread.
  GnssFusion fusion_;
  // Output of GnssFusion::collect at one keyframe.
  std::unique_ptr<std::array<common::GnssMeasurement, kMaxAuxQueue>> gnss_out_;
  // ADR-022 output of GnssFusion::take_prealign; nullptr unless gnss.attach_prealign_fixes.
  std::unique_ptr<std::array<EarlyFactor, kMaxAuxQueue>> early_out_;
  // ADR-022: the pre-alignment factors taken at one keyframe, in order; reserved
  // gnss.prealign_max_fixes (the most GnssFusion buffers) when gnss.attach_prealign_fixes.
  std::vector<EarlyFactor> prealign_factors_;
  bool gnss_reject_streak_ = false;
  bool track_restart_logged_ = false;      // one log line until the next alignment
  bool track_fe_disagree_logged_ = false;  // one log line per run (backlog G3)
  std::uint64_t n_alignments_seen_ = 0;    // observer only: alignments reported so far
  int loop_skip_ = 0;  // keyframes left to skip after an accepted loop (min_interval_keyframes)
  // KeyIds are dense from 0 (backend::Graph::add_keyframe): the newest id + 1, 0 before keyframe 0.
  std::size_t n_known_keyframes_ = 0;
  // Gravity-factor state (ADR-020): added at keyframe 0; checked once.
  bool gravity_factor_added_ = false;
  bool gravity_factor_checked_ = false;
  bool backend_failure_streak_ = false;
  bool defer_publish_ = false;  // ADR-033 backend thread (set_defer_publish)
  BackendCounters counters_;
  // ADR-033 decision 7: diagnostics only (wall time), never read by the estimation.
  LatencyRecorder keyframe_ms_;
  LatencyRecorder loop_search_ms_;
  // Test-only seam (CoreTestHooks); nullptr in production.
  const CoreTestHooks* hooks_ = nullptr;

  [[nodiscard]] CoreObserver* observer() const;
};

}  // namespace mss::pipeline::detail
