#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <vector>

#include "mss/pipeline/config.hpp"

namespace mss::pipeline::detail {

/// The estimator threads (ADR-033): the front-end is the caller's thread (run_once / flush), the
/// backend and loop threads are created by Estimator::start().
enum class ThreadRole : std::uint8_t { kFrontend = 0, kBackend = 1, kLoop = 2 };

/// ADR-033 decision 6: applies realtime.* (core pinning, SCHED_FIFO, nice, mlockall) to the
/// calling thread. Linux only (pthread_setaffinity_np, pthread_setschedparam, setpriority on the
/// thread id, mlockall). A setting that cannot be applied (no CAP_SYS_NICE / rtprio / nice /
/// memlock limit, a core that does not exist or is outside the process's cpuset, another OS) logs
/// one warning per thread role and counts in n_failed(); nothing throws or aborts.
///
/// Requested settings (each counts once in n_applied() or n_failed() per apply() call):
///   front-end: pin to frontend_core (pin_cores, core >= 0), SCHED_FIFO at frontend_priority
///     (frontend_sched_fifo), mlockall (lock_memory);
///   backend / loop: pin to backend_core / loop_core (pin_cores, core >= 0), nice
///     (backend_nice / loop_nice != 0).
/// A thread inherits the core mask and policy of the thread that creates it, so the backend and
/// loop threads first undo what they may have inherited from the front-end: SCHED_FIFO (back to
/// SCHED_OTHER) and, with pin_cores, a role core of -1 gets the mask the process had when this
/// object was built. These resets count only when they fail.
///
/// Ownership/threading: owned by Estimator::Impl; apply() is called by each thread on itself, the
/// counters are atomic. Not on a hot path (once per thread start).
class ThreadSetup {
 public:
  /// Reads the calling thread's core mask (the "unpinned" mask, see above). Never throws on a
  /// failed read (then -1 cores are left as inherited).
  explicit ThreadSetup(const RealtimeConfig& cfg);

  /// Applies the settings of `role` to the calling thread.
  void apply(ThreadRole role);

  [[nodiscard]] std::uint64_t n_applied() const { return n_applied_.load(); }
  [[nodiscard]] std::uint64_t n_failed() const { return n_failed_.load(); }

 private:
  void ok() { n_applied_.fetch_add(1); }
  // Counts a failure and logs it, once per role (later failures of that role are only counted).
  void fail(ThreadRole role, const char* what, int err);
  void pin(ThreadRole role, int core);
  void restore_mask(ThreadRole role);
  void undo_fifo(ThreadRole role);
  void set_nice(ThreadRole role, int nice);
  void set_fifo(ThreadRole role, int priority);
  void lock_memory(ThreadRole role);

  RealtimeConfig cfg_;
  std::vector<int> process_cores_;  // the mask at construction (CPU indices), empty if unknown
  std::atomic<std::uint64_t> n_applied_{0};
  std::atomic<std::uint64_t> n_failed_{0};
  std::array<std::atomic<bool>, 3> warned_{};  // by ThreadRole
};

/// CPU time (ns) the calling thread has used since it started (CLOCK_THREAD_CPUTIME_ID); 0 where
/// the clock does not exist. Diagnostics only (never part of an estimate). About one syscall.
std::int64_t thread_cpu_ns();

}  // namespace mss::pipeline::detail
