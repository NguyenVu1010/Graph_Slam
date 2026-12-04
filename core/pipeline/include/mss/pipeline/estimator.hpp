#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include <Eigen/Core>

#include "mss/common/result.hpp"
#include "mss/common/scan_frame.hpp"
#include "mss/common/types.hpp"
#include "mss/pipeline/config.hpp"
#include "mss/pipeline/graph_snapshot.hpp"
#include "mss/pipeline/map_export.hpp"

namespace mss::pipeline {

/// The estimator: owns every module instance, the bounded queues and (ADR-033) the only
/// thread in core. Apps (bench, ros2_node) talk only to this class.
///
/// Message flow: push_*() copy a message into a bounded queue and return at once (never
/// block). The front-end (IMU initialisation, deskew, scan matching, keyframe decision) runs
/// inside run_once() / flush() on the caller's thread. The keyframe backend (graph, keyframe
/// store, loop closure, GNSS fusion, the map writer) runs on the same thread with
/// `deterministic: true` (the sequential path, bit-reproducible), or on the estimator's backend
/// thread between start() and stop() with `deterministic: false` (ADR-033): the front-end then
/// queues keyframes, GNSS fixes and prune requests to it and applies its corrections (T_corr) at
/// a later scan boundary.
///
/// IMU coverage gating: a queued scan is processed only once an IMU sample with
/// `t >= scan_end_time(scan)` (its ordering key) has been accepted by push_imu, so the
/// IMU samples of the whole scan span are in hand before the scan (deskew, propagation).
/// Until then the scan, and everything after it in key order, stays queued. Callers may
/// therefore call run_once() as often as they like: processing early never reorders or
/// starves a scan. flush() ignores the gate (end of data).
///
/// The modules (IMU static initialisation, deskew, scan matching, keyframes, backend::Graph,
/// ADR-016 keyframe store and map cache, GNSS and wheel factors) follow
/// docs/derivations/pipeline.md. The loop-closure search (candidates, Scan Context, ICP
/// verification) runs inside the backend on the sequential path, and on the estimator's loop
/// thread between start() and stop() with `deterministic: false` and loop_closure.enabled
/// (ADR-033 decision 9); the backend keeps PCM and adds the loop factors.
///
/// Keyframe-boundary duties of the estimator (contract for imu, odom and backend):
///   - keyframe time = scan `t_start`;
///   - after `imu::Preintegrator::reset()` the estimator re-feeds the last IMU sample of
///     the previous interval as the first sample of the new one;
///   - before `backend::Graph::add_odom_factor` the estimator checks
///     `|OdomDelta.t0 - t_i|` and `|OdomDelta.t1 - t_j|` `<= 1.5 x` the observed wheel
///     sample period (interval between consecutive accepted WheelSamples) and drops the
///     factor with one log line otherwise.
///
/// Ownership/threading: one instance per process, owned by the app. Every public method must be
/// called from one thread (the caller's, which is the front-end thread). The backend thread
/// touches only the backend and its channel (ADR-033): the queues are single-producer
/// single-consumer, the map is an immutable snapshot, the backend counters are a copy published
/// under a mutex held for one copy, and visit_map() / export_map() / graph_snapshot() take the
/// backend's lock (see there).
class Estimator {
 public:
  /// Per-run counters, all since construction.
  struct Stats {
    std::uint64_t n_scans = 0;            ///< scans processed by run_once() / flush()
    std::uint64_t n_imu = 0;              ///< IMU samples processed by run_once() / flush()
    std::uint64_t n_gnss = 0;             ///< GNSS fixes processed by run_once() / flush()
    std::uint64_t n_odom = 0;             ///< wheel samples processed by run_once() / flush()
    std::uint64_t n_dropped_scans = 0;    ///< scans discarded by push_scan (queue full or too big)
    std::uint64_t n_rejected_imu = 0;     ///< samples refused by push_imu (non-increasing t)
    std::uint64_t n_dropped_imu = 0;      ///< queued IMU samples overwritten (IMU queue full)
    std::uint64_t n_dropped_aux = 0;      ///< queued GNSS + wheel messages overwritten (full)
    std::uint64_t n_keyframes = 0;        ///< keyframes added to the backend graph (threaded: sent)
    std::uint64_t n_match_failures = 0;   ///< scans whose scan matching failed (IMU fallback)
    std::uint64_t n_skipped_scans = 0;    ///< processed scans that produced no estimate
    std::uint64_t n_uncovered_scans = 0;  ///< of those: IMU does not span the scan (EOF,
                                          ///< or IMU starting after the LiDAR)
    std::uint64_t n_map_rebuilds = 0;     ///< VoxelMap rebuilds after a keyframe correction
    std::uint64_t n_degenerate_keyframes = 0;      ///< keyframes whose LiDAR factor had a flagged
                                                   ///< (degenerate) direction (degeneracy.enabled)
    std::uint64_t n_degenerate_rot_keyframes = 0;  ///< of those: a flagged direction is mostly
                                                   ///< rotation (|phi_k| > |rho_k|)
    std::uint64_t n_gnss_factors = 0;              ///< GNSS factors added to the graph
    std::uint64_t n_odom_factors = 0;              ///< wheel-odometry factors added to the graph
    std::uint64_t n_gnss_late = 0;           ///< GNSS fixes older than the last processed scan
    std::uint64_t n_gnss_ring_overflow = 0;  ///< GNSS fixes dropped: waiting-for-IMU ring full
    std::uint64_t n_gnss_unfused_eof = 0;    ///< GNSS fixes after the last IMU sample at flush()
    std::uint64_t n_gnss_realign = 0;  ///< GNSS aligner restarts after gnss.max_consecutive_rejects
    /// Design 2b (gnss.align_yaw_from_track with wheel data): chunks at which the track-yaw
    /// aligner found the GNSS track and the wheel travel in disagreement (wheels turning on a
    /// still robot, slipping wheels, or an odometer with a wrong scale). It grows all the time
    /// with an odometer that over-reads by 2x or more, which then never aligns.
    std::uint64_t n_gnss_wheel_mismatch = 0;
    /// Backlog G3 (gnss.align_yaw_frontend_travel with wheel data): chunks at which the track-yaw
    /// aligner's front end, observing the travel axis, held the robot still while the wheels
    /// moved (by more than gnss.align_yaw_min_wheel_travel_m beyond it). The front end decides:
    /// right for wheels spinning on a still robot; wrong when the LiDAR sees surroundings that
    /// move with the robot (a lift, a pushed cart), and then the alignment waits while it grows.
    std::uint64_t n_gnss_frontend_wheel_disagree = 0;
    /// Backlog G9 (wheel_odom.enabled): wheel-sample gaps longer than
    /// gnss.align_yaw_wheel_gap_periods nominal periods, across which the track-yaw odometer
    /// interpolates (and bounds the error). A count that grows while driving means a wheel
    /// driver that drops messages or stops publishing at standstill.
    std::uint64_t n_wheel_gap_bounded = 0;
    /// gnss.attach_prealign_fixes (ADR-022), fixes received before the first alignment:
    /// added as factors; of those, static-window fixes on keyframe 0; dropped because the
    /// buffer (gnss.prealign_max_fixes) was full; received before keyframe 0 but outside its
    /// static window, or keyframe 0 not at rest; rejected by the chi-square gate at release.
    /// A fix before keyframe 0 that fails gate_fix counts in n_gnss_rejected.
    std::uint64_t n_gnss_prealign_attached = 0;
    std::uint64_t n_gnss_prealign_static = 0;
    std::uint64_t n_gnss_prealign_dropped = 0;
    std::uint64_t n_gnss_prealign_not_static = 0;
    std::uint64_t n_gnss_prealign_rejected = 0;
    std::uint64_t n_nonfinite_imu = 0;  ///< IMU samples dropped (non-finite acc or gyro)
    /// keyframe-0 gravity factor not added: the init window failed the rest gate (ADR-020)
    std::uint64_t n_gravity_factor_gated = 0;
    /// keyframe-0 gravity factor removed by backend.static_gravity_chi2_gate (ADR-020)
    std::uint64_t n_gravity_factor_removed = 0;
    /// keyframe-0 gravity factor kept without a check: the innovation statistic could not be
    /// evaluated (innovation covariance not positive definite, or no estimate) (ADR-020)
    std::uint64_t n_gravity_factor_unchecked = 0;
    /// Loop closure (ADR-026, loop_closure.enabled; all 0 when off): keyframes searched;
    /// loop factors that entered the graph (with PCM, ADR-028: also a loop that enters later
    /// than its detection or comes back, one count each time; removals are in
    /// n_loops_removed); searches whose verified candidate failed the ICP acceptance gates or
    /// the ambiguity check (a candidate that failed only the Scan Context gate is not
    /// counted).
    std::uint64_t n_loop_searches = 0;
    std::uint64_t n_loops_accepted = 0;
    std::uint64_t n_loops_rejected = 0;
    /// ADR-028 (loop_closure.pcm_enabled): verified loops not selected by PCM when proposed;
    /// selected loops removed from the graph later (inconsistent with newer ones); candidates
    /// rejected because the graph could not give the relative marginal (graph_covariance_gate).
    std::uint64_t n_loops_pcm_rejected = 0;
    std::uint64_t n_loops_removed = 0;
    std::uint64_t n_loops_no_marginal = 0;
    /// ADR-030 (loop_closure.kernel_release): loop factors that entered the graph without the
    /// Cauchy kernel (one count each time a loop gains a partner; counted once the update that
    /// adds it succeeds).
    std::uint64_t n_loops_released = 0;
    std::uint64_t n_map_points = 0;  ///< points in the VoxelMap cache now (ADR-007)
    /// map points refreshed in place by map.min_point_dist_m since construction (summed
    /// over map rebuilds; ADR-007 amendment)
    std::uint64_t n_map_spacing_replaced = 0;
    /// ADR-033 map snapshots (MapPublisher): updates dropped for want of a free buffer (the map
    /// is then rebuilt from the keyframe window), and buffers copied whole instead of replaying
    /// the logged operations. Both 0 in a normal run.
    std::uint64_t n_map_publish_skipped = 0;
    std::uint64_t n_map_full_copies = 0;
    /// ADR-033 backend thread (deterministic: false, between start() and stop(); all 0 on the
    /// sequential path). Full-queue policy: the sender refuses and counts, never waits.
    /// Keyframes the front-end could not hand over (message queue full or every keyframe cloud
    /// buffer still in use): that scan stays a non-keyframe and the next scan retries, so a
    /// backlogged backend counts one per scan.
    std::uint64_t n_backend_keyframes_dropped = 0;
    std::uint64_t n_backend_fixes_dropped = 0;    ///< GNSS fixes refused (message queue full)
    std::uint64_t n_backend_prunes_dropped = 0;   ///< prune requests refused (retried next scan)
    std::uint64_t n_backend_updates_dropped = 0;  ///< BackendUpdates refused (update queue full)
    std::uint64_t n_backend_corrections = 0;      ///< backend corrections the front-end applied
    /// ADR-033 loop thread (decision 9; loop_closure.enabled, deterministic: false): keyframes
    /// whose loop search was not handed over because every loop slot was in flight (refused and
    /// counted, the backend never waits).
    std::uint64_t n_loop_requests_dropped = 0;
    /// Wall time (ms) from a keyframe reaching the backend to a loop of its search entering the
    /// graph, mean and max over the loops counted in n_loops_accepted (0 without one). On the
    /// sequential path the search runs inside that keyframe's backend step; with the loop thread
    /// the result enters at the next keyframe the backend handles (or at stop()).
    double loop_latency_ms_mean = 0.0;
    double loop_latency_ms_max = 0.0;
    double push_scan_us_p50 = 0.0;  ///< us, median wall time of push_scan()
    double push_scan_us_p95 = 0.0;  ///< us, 95th percentile wall time of push_scan()
    /// ADR-033 decision 7, per-thread load (wall time from std::chrono::steady_clock, CPU time
    /// from each thread's CPU clock; diagnostics only, never part of an estimate). Backend: wall
    /// time of each keyframe the backend handles (graph update, optimize, store, map; on the
    /// sequential path it also holds the loop search, on the backend thread it does not). Loop:
    /// wall time of each loop search (candidates, Scan Context, ICP, gates), on whichever thread
    /// runs it. p50 / p95 nearest-rank over the most recent 4096 samples, max and n over all.
    double backend_keyframe_ms_p50 = 0.0;
    double backend_keyframe_ms_p95 = 0.0;
    double backend_keyframe_ms_max = 0.0;
    std::uint64_t n_backend_keyframe_samples = 0;
    double loop_search_ms_p50 = 0.0;
    double loop_search_ms_p95 = 0.0;
    double loop_search_ms_max = 0.0;
    std::uint64_t n_loop_search_samples = 0;
    /// CPU time (s) of the caller's thread inside run_once() / flush() (the front-end; on the
    /// sequential path it includes the backend and the loop search), and of the backend and loop
    /// threads over their lifetime (0 when they never ran). 0 where the OS has no per-thread CPU
    /// clock. Divided by the run's wall time: the share of one core each thread used. Threads
    /// that GTSAM / TBB create are not in any of them.
    double frontend_cpu_s = 0.0;
    double backend_cpu_s = 0.0;
    double loop_cpu_s = 0.0;
    /// ADR-033 decision 6 (realtime.*): scheduling settings applied, and settings that could not
    /// be (no privilege, no such core, not Linux; each logged once per thread). Both 0 with the
    /// defaults.
    std::uint64_t n_realtime_applied = 0;
    std::uint64_t n_realtime_failures = 0;
  };

  /// Builds every module and reserves every buffer: a pool of
  /// `realtime.scan_queue_depth + 2` ScanFrames of `realtime.max_points_per_scan` points,
  /// the IMU queue (`imu_queue_depth`) and the GNSS/wheel queues (`aux_queue_depth`).
  /// No allocation happens after the constructor on the push_* paths and on run_once /
  /// flush for non-keyframe scans (Status errors returned there use string literals, see
  /// result.hpp); keyframe scans allocate inside backend::Graph (see run_once()).
  /// Preconditions: `cfg` comes from load_config (validated).
  /// Errors: throws (initialisation may throw) std::invalid_argument from module
  ///   constructors or when a realtime.*_queue_depth is <= 0 or above its compile-time
  ///   maximum in bounded_queue.hpp (the message names the key), std::bad_alloc.
  /// Hot path: no.
  /// Tests: Task 8 test_estimator (PushScanCopiesWithoutAlloc), E-01..E-03.
  explicit Estimator(const Config& cfg);
  ~Estimator();
  Estimator(const Estimator&) = delete;
  Estimator& operator=(const Estimator&) = delete;
  /// Movable (the state lives behind one pointer allocated by the constructor); a
  /// moved-from Estimator may only be destroyed or assigned to.
  Estimator(Estimator&&) noexcept;
  Estimator& operator=(Estimator&&) noexcept;

  /// Copies `scan` (memcpy of the SoA arrays, no allocation) into a free pool frame and
  /// queues it. The caller keeps ownership of `scan` and may reuse it immediately.
  /// When the scan queue is full, the OLDEST queued scan is dropped, the new one is
  /// queued, n_dropped_scans is incremented, and the call returns
  /// Status::error("scan queue full, dropped oldest") (latency over completeness).
  /// Frames: scan in l, per-point times relative to scan.t_start. Units: m, ns.
  /// Errors: also Status::error("scan larger than max_points_per_scan") when
  ///   scan.size() > realtime.max_points_per_scan; that scan is not queued and counts in
  ///   n_dropped_scans.
  /// Ordering is not checked here; run_once() processes in key order (scan end time),
  /// see run_once().
  /// Hot path: yes (per scan, caller's thread): no allocation on the success path and on
  ///   error paths that use string literals (all of them here), no exception; logs at
  ///   most one warning per call.
  /// Tests: Task 8 test_estimator (PushScanCopiesWithoutAlloc, ScanQueueFullDropsOldest),
  ///   E-03.
  common::Status push_scan(const common::ScanFrame& scan);

  /// Queues one IMU sample.
  /// Errors: Status::error("imu timestamp not increasing") when `s.t <=` the previous
  ///   ACCEPTED sample's t; the sample is dropped and n_rejected_imu incremented (no
  ///   log: hot path; callers watch the counter).
  ///   When the IMU queue is full (a configuration error, ADR-005) the oldest sample is
  ///   dropped, n_dropped_imu is incremented (no log: hot path; callers watch the
  ///   counter), and the call returns Status::error("imu queue full, dropped oldest").
  /// Frames: b. Units: m/s^2, rad/s, ns.
  /// Hot path: yes (per IMU sample): no allocation on the success path and on error paths
  ///   that use string literals (all of them here), no logging, no exception.
  /// Tests: Task 8 test_estimator (ImuNonIncreasingRejected), E-03.
  common::Status push_imu(const common::ImuSample& s);

  /// Queues one GNSS fix (aux queue, depth aux_queue_depth). Queued regardless of
  /// gnss.enabled; the flag only decides whether run_once() uses the fix (it is counted
  /// in n_gnss either way).
  /// Queue full: oldest dropped, n_dropped_aux incremented (no log),
  /// Status::error("gnss queue full, dropped oldest").
  /// Frames: m.p_e_g in e. Units: m, m^2.
  /// Hot path: no (5 Hz) but allocation-free (literal error reasons). Tests: E-01, E-03.
  common::Status push_gnss(const common::GnssMeasurement& m);

  /// Queues one wheel-odometry sample (aux queue, depth aux_queue_depth). Queued
  /// regardless of wheel_odom.enabled; the flag only decides whether run_once() uses it
  /// (counted in n_odom either way).
  /// Queue full: oldest dropped, n_dropped_aux incremented (no log),
  /// Status::error("odom queue full, dropped oldest").
  /// Units: m/s, rad/s. Hot path: yes (50 Hz), allocation-free (literal error reasons).
  /// Tests: E-01, E-03.
  common::Status push_odom(const common::WheelSample& s);

  /// Copy of the most recent estimate. Until the IMU is initialised (imu.init_window_s of
  /// still data before a scan) and the first keyframe exists it is a default-constructed
  /// Estimate (state.t == Timestamp{}, identity pose, keyframe_id 0); callers detect
  /// "no estimate yet" by `state.t == Timestamp{}`.
  /// Afterwards: state.t = `t_start` of the last scan that produced an estimate; T_w_b,
  /// v_w_b and bias from the front-end state (optimised keyframe state on keyframe scans,
  /// scan-matched pose plus IMU-predicted velocity otherwise, IMU prediction when scan
  /// matching fails); cov = marginal of the keyframe or the scan-match covariance in b
  /// (unchanged from the previous estimate when scan matching fails); keyframe_id = last
  /// keyframe.
  /// Frames: state.T_w_b, v_w_b in w; cov [rho, phi] of T_w_b. Hot path: no allocation.
  /// Tests: Task 8 test_estimator (LatestStateTimestampFollowsScans), E-01.
  common::Estimate latest_state() const;

  /// Deterministic driver: on the caller's thread, drains the queues in key order until
  /// the first uncovered scan, then returns. A scan's ordering key is its end time
  /// `t_start + max(t_offset_ns)`; other messages use `t`. run_once() merges the queue
  /// heads by that key (k-way merge; ties: IMU, wheel, GNSS, scan); each queue is FIFO
  /// and assumed sorted by its producer (IMU is checked by push_imu, others are not).
  /// IMU coverage gate: a scan is processed only when an IMU sample with `t >= key` has
  /// been accepted by push_imu; otherwise run_once() returns after processing everything
  /// that precedes that scan, leaving the scan and every later message queued (so an IMU
  /// sample at exactly `key` is processed before the scan it covers). With
  /// `deterministic: true` this (plus flush()) is the only way processing happens, and
  /// two runs over the same input produce bit-identical results (E-02).
  /// Errors: none returned; per-message failures are logged and counted.
  /// Hot path: yes (per scan); allocation-free on non-keyframe scans. Keyframe scans
  ///   allocate inside backend::Graph (GTSAM iSAM2) and when a KeyframeStore slot grows.
  /// Tests: Task 8 test_estimator (RunOnceDrainsQueues, ScanWaitsForImuCoverage), E-02.
  void run_once();

  /// End of data: like run_once() but without the IMU coverage gate, so every queued
  /// message is processed in key order and all queues are empty on return. Call once
  /// when the input ends (bench at EOF, node shutdown).
  /// A scan whose end no IMU sample reaches (data ends mid-scan) is consumed (n_scans,
  /// n_skipped_scans, n_uncovered_scans) without an estimate update. Then, with the backend
  /// thread running, stop(): the outputs (keyframe poses, loops, map) are complete on return.
  /// Errors: none returned. Hot path: no (once); allocates only as run_once() does.
  /// Tests: Task 8 test_estimator (ScanWaitsForImuCoverage), bench component tests.
  void flush();

  /// ADR-033: with `deterministic: false`, starts the backend thread (the front-end stays on the
  /// caller's thread, in run_once() / flush()). From then on a keyframe, a GNSS fix or a prune
  /// request is queued to the backend (SPSC, kBackendQueueDepth messages, kKeyframeCloudSlots
  /// keyframe clouds in flight); when that is full it is refused and counted
  /// (Stats::n_backend_*_dropped), the front-end never waits. The backend's estimate of a keyframe
  /// comes back as an update; the front-end applies it at the start of the first scan whose map
  /// snapshot holds that keyframe, as T_corr = T_w_b(opt) * T_w_b(sent)^-1 on its state.
  /// The backend thread waits on a condition variable (notified after each push, timed wait as a
  /// fallback), never spins. Runs are then not bit-reproducible. Already running: no-op. With
  /// `deterministic: true`: no-op (log line), everything runs in run_once(). Never throws (a
  /// thread that cannot be created is logged and the estimator stays sequential).
  /// With loop_closure.enabled it also starts the loop thread (ADR-033 decision 9): the backend
  /// hands each keyframe's loop search to it (kLoopSlots searches in flight; when all are taken
  /// the search is refused and counted in Stats::n_loop_requests_dropped) and applies the
  /// verified loops it returns (PCM, loop factor) at the next keyframe it handles. If the loop
  /// thread cannot be created, the backend searches itself. Each new thread first applies its
  /// realtime.* settings (decision 6, see apply_frontend_realtime()).
  /// Tests: test_estimator_threads (EstimatorThreads.*), Estimator.StartStopAreNoOps.
  void start();

  /// Stops the backend thread: it handles every message queued so far and waits for the loop
  /// searches in flight, whose loops enter the graph; then it is joined, then the loop thread,
  /// and the updates the backend sent are applied to the front-end (latest_state() included);
  /// afterwards the estimator runs sequentially (start() may be called again). flush() does the
  /// same at the end of data, and the destructor too. No-op without a running thread. Never
  /// throws.
  /// Tests: EstimatorThreads.StartStopJoinCleanly, StalledBackendDoesNotStallFrontEnd,
  /// StalledLoopThreadDoesNotStallFrontEndOrBackend.
  void stop();

  /// ADR-033 decision 6: applies the front-end's realtime.* settings to the CALLING thread, which
  /// must be the thread that calls run_once() / flush(): with pin_cores and frontend_core >= 0 it
  /// pins it to that core; with frontend_sched_fifo it switches it to SCHED_FIFO at
  /// frontend_priority; with lock_memory it locks the process memory (mlockall, current and
  /// future pages). The backend and loop threads apply their own settings when start() creates
  /// them (backend_core / loop_core, backend_nice / loop_nice) and first drop the SCHED_FIFO they
  /// may inherit from this thread, so the call order with start() does not matter. Other threads
  /// the app creates on this thread afterwards inherit its core and policy: create them first.
  /// Works in both modes (pinning and FIFO do not change a deterministic result). Call once, at
  /// start-up. Linux only; a setting that cannot be applied (no CAP_SYS_NICE / rtprio / memlock
  /// limit, a core outside the cpuset, another OS) logs one warning and counts in
  /// Stats::n_realtime_failures, the run goes on. With the defaults: no-op. Never throws.
  /// Tests: EstimatorThreads.RealtimeSettingsAppliedOrCounted, Config.RealtimeKeysValidated.
  void apply_frontend_realtime();

  /// Snapshot of the counters. push_scan percentiles come from a fixed ring holding the
  /// most recent 4096 push_scan() durations measured with std::chrono::steady_clock (wall time,
  /// diagnostics only; never used by the estimation, so E-02 determinism is unaffected).
  /// Percentiles are nearest-rank on the `n = min(count, 4096)` stored samples:
  /// `p_q = sorted[ceil(q * n) - 1]` (q = 0.50, 0.95).
  /// 0.0 before the first push_scan(). Tests: Task 8 test_estimator.
  Stats stats() const;

  /// Global map, keyframe by keyframe (ADR-016 decision 6, amendment 2026-10-29): calls
  /// `visit` once per keyframe still in the keyframe store, oldest first, with its stored cloud
  /// in l and T_w_l = T_w_b(k) * T_b_l, where T_w_b(k) is the backend's optimised pose at the
  /// time of this call. So a later backend correction (GNSS, loop closure) moves the points
  /// of every keyframe on the next call. Not the VoxelMap cache (the scan-matching window).
  /// Keyframes the backend has no estimate for (no-GTSAM stub build, failed optimize) are
  /// skipped and counted in n_no_pose; keyframes evicted by map.max_keyframes are not in the
  /// map (n_evicted). Before the first keyframe: ok with n_keyframes 0.
  /// Errors: Status error "map export: no stored keyframe has a backend pose" when the store
  ///   holds keyframes but none has an estimate.
  /// Thread contract: call it from the thread that calls run_once() / flush(), between those
  ///   calls (as mss_bench does at the end of a run, the ROS node on demand at about 1 Hz). While
  ///   the backend thread runs (ADR-033) it holds the backend lock for the whole visit, so it
  ///   waits for the message the backend is handling (an optimisation, a loop search) and the
  ///   backend waits for it: call it off the scan-rate path. Never waits on the sequential path.
  /// Allocation: none itself (the visitor may). Hot path: no (on demand, O(stored points)).
  /// Tests: test_map_export_component (MapExportComponent*), test_map_downsample.
  common::Result<MapExportInfo> visit_map(const MapKeyframeVisitor& visit) const;

  /// The global map as points in w: visit_map() with every point transformed by its T_w_l
  /// (computed in double, stored as float), then voxel-grid centroids of edge
  /// map_export.voxel_m (0, the default: no extra downsampling, so the points are the store's,
  /// at map.keyframe_voxel_m). `out` is cleared first; its order is deterministic (keyframe id,
  /// then point order; with downsampling, first-met voxel order).
  /// Errors, frames, thread contract: as visit_map(); on error `out` is empty.
  /// Allocation: yes (`out`, the voxel hash); off the hot path.
  /// Tests: test_map_export_component (MapExportComponent*), test_map_downsample, E-01 with
  /// mss_bench --map-out.
  common::Result<MapExportInfo> export_map(std::vector<Eigen::Vector3f>& out) const;

  /// The keyframes and loops of the backend graph, for live display and saving (ADR-031):
  /// `out` is cleared, then filled with every keyframe the backend has an estimate for (id order,
  /// T_w_b(k) the optimised pose at the time of this call, as visit_map() uses; keyframes evicted
  /// by map.max_keyframes included) and every loop that entered the graph with its state
  /// (GraphSnapshot). `out` keeps its capacity between calls, so a caller that reuses it
  /// allocates only when the graph grew. Before the first keyframe: ok and empty.
  /// Errors: Status error "graph snapshot: no keyframe has a backend pose" when keyframes exist
  ///   but the backend has an estimate for none (no-GTSAM stub build); `out` is then empty.
  /// Thread contract: as visit_map() (the thread that calls run_once() / flush(), between those
  ///   calls; the backend lock while the backend thread runs).
  /// Hot path: no (on demand, about 1 Hz; O(keyframes + loops) backend reads). Never called by
  ///   the estimator itself, so it cannot change an estimate.
  /// Tests: test_loop_component (expect_snapshot in PipelinePcmRemovesAWrongLoopAndReAddsTheTrueOne
  ///   and KernelReleaseAppliesACorroboratedCorrection), test_map_export_component
  ///   (GraphSnapshotKeepsEvictedKeyframes), test_estimator (GraphSnapshotEmptyBeforeData).
  common::Status graph_snapshot(GraphSnapshot& out) const;

 private:
  // Queues (~0.3 MB at the compile-time maxima of bounded_queue.hpp), the ScanFrame pool
  // and the counters live in one block allocated by the constructor, so an Estimator is
  // cheap to hold on the stack of any thread.
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mss::pipeline
