#include "thread_setup.hpp"

#include <cerrno>
#include <cstddef>
#include <string>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif
#if defined(__unix__) || defined(__APPLE__)
#include <ctime>
#endif

#include "mss/common/logger.hpp"
#include "mss/common/timestamp.hpp"

namespace mss::pipeline::detail {
namespace {

const char* role_name(ThreadRole role) {
  switch (role) {
    case ThreadRole::kFrontend:
      return "front-end";
    case ThreadRole::kBackend:
      return "backend";
    case ThreadRole::kLoop:
      return "loop";
  }
  return "?";
}

// strerror() is not thread-safe; the errors these calls return, with the usual cause.
std::string error_text(int err) {
  switch (err) {
    case EPERM:
      return "EPERM: not permitted (needs CAP_SYS_NICE, or an rtprio / nice limit; see "
             "docs/realtime.md)";
    case EACCES:
      return "EACCES: not permitted (see docs/realtime.md)";
    case EINVAL:
      return "EINVAL: invalid value (a core that does not exist or is outside the cpuset?)";
    case ENOMEM:
      return "ENOMEM: over the memlock limit (ulimit -l; see docs/realtime.md)";
    case ENOSYS:
      return "not supported on this platform";
    default:
      return "errno " + std::to_string(err);
  }
}

}  // namespace

ThreadSetup::ThreadSetup(const RealtimeConfig& cfg) : cfg_(cfg) {
#if defined(__linux__)
  if (cfg_.pin_cores) {
    cpu_set_t set;
    CPU_ZERO(&set);
    if (pthread_getaffinity_np(pthread_self(), sizeof(set), &set) == 0) {
      for (int c = 0; c < CPU_SETSIZE; ++c) {
        if (CPU_ISSET(c, &set)) {
          process_cores_.push_back(c);
        }
      }
    }
  }
#endif
}

void ThreadSetup::fail(ThreadRole role, const char* what, int err) {
  n_failed_.fetch_add(1);
  if (!warned_[static_cast<std::size_t>(role)].exchange(true)) {
    common::log_warn(std::string("realtime: ") + role_name(role) + " thread: " + what +
                     " failed, " + error_text(err) +
                     "; running without it (counted in n_realtime_failures, warned once per "
                     "thread)");
  }
}

void ThreadSetup::apply(ThreadRole role) {
  switch (role) {
    case ThreadRole::kFrontend:
      if (cfg_.pin_cores && cfg_.frontend_core >= 0) {
        pin(role, cfg_.frontend_core);
      }
      if (cfg_.frontend_sched_fifo) {
        set_fifo(role, cfg_.frontend_priority);
      }
      if (cfg_.lock_memory) {
        lock_memory(role);
      }
      return;
    case ThreadRole::kBackend:
    case ThreadRole::kLoop: {
      const bool backend = role == ThreadRole::kBackend;
      const int core = backend ? cfg_.backend_core : cfg_.loop_core;
      const int nice = backend ? cfg_.backend_nice : cfg_.loop_nice;
      undo_fifo(role);
      if (cfg_.pin_cores) {
        if (core >= 0) {
          pin(role, core);
        } else {
          restore_mask(role);
        }
      }
      if (nice != 0) {
        set_nice(role, nice);
      }
      return;
    }
  }
}

void ThreadSetup::pin(ThreadRole role, int core) {
#if defined(__linux__)
  if (core >= CPU_SETSIZE) {
    fail(role, "core pinning", EINVAL);
    return;
  }
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(static_cast<std::size_t>(core), &set);
  const int err = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
  if (err != 0) {
    fail(role, "core pinning", err);
    return;
  }
  ok();
  common::log_info(std::string("realtime: ") + role_name(role) + " thread pinned to core " +
                   std::to_string(core));
#else
  (void)core;
  fail(role, "core pinning", ENOSYS);
#endif
}

void ThreadSetup::restore_mask(ThreadRole role) {
#if defined(__linux__)
  if (process_cores_.empty()) {
    return;  // unknown: keep what was inherited
  }
  cpu_set_t set;
  CPU_ZERO(&set);
  for (const int c : process_cores_) {
    CPU_SET(static_cast<std::size_t>(c), &set);
  }
  const int err = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
  if (err != 0) {
    fail(role, "restoring the process core mask", err);
  }
#else
  (void)role;
#endif
}

void ThreadSetup::undo_fifo(ThreadRole role) {
#if defined(__linux__)
  int policy = SCHED_OTHER;
  sched_param param{};
  if (pthread_getschedparam(pthread_self(), &policy, &param) != 0 || policy == SCHED_OTHER) {
    return;
  }
  param.sched_priority = 0;
  const int err = pthread_setschedparam(pthread_self(), SCHED_OTHER, &param);
  if (err != 0) {
    fail(role, "leaving the inherited real-time policy", err);
  }
#else
  (void)role;
#endif
}

void ThreadSetup::set_nice(ThreadRole role, int nice) {
#if defined(__linux__)
  // Linux (not POSIX): PRIO_PROCESS with a thread id sets that thread's nice only.
  const auto tid = static_cast<id_t>(syscall(SYS_gettid));
  if (setpriority(PRIO_PROCESS, tid, nice) != 0) {
    fail(role, "nice", errno);
    return;
  }
  ok();
  common::log_info(std::string("realtime: ") + role_name(role) + " thread nice " +
                   std::to_string(nice));
#else
  (void)nice;
  fail(role, "nice", ENOSYS);
#endif
}

void ThreadSetup::set_fifo(ThreadRole role, int priority) {
#if defined(__linux__)
  sched_param param{};
  param.sched_priority = priority;
  const int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
  if (err != 0) {
    fail(role, "SCHED_FIFO", err);
    return;
  }
  ok();
  common::log_info(std::string("realtime: ") + role_name(role) + " thread SCHED_FIFO priority " +
                   std::to_string(priority));
#else
  (void)priority;
  fail(role, "SCHED_FIFO", ENOSYS);
#endif
}

void ThreadSetup::lock_memory(ThreadRole role) {
#if defined(__linux__)
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    fail(role, "mlockall", errno);
    return;
  }
  ok();
  common::log_info("realtime: process memory locked (mlockall)");
#else
  fail(role, "mlockall", ENOSYS);
#endif
}

std::int64_t thread_cpu_ns() {
#if defined(__unix__) || defined(__APPLE__)
  timespec ts{};
  if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) != 0) {
    return 0;
  }
  return static_cast<std::int64_t>(ts.tv_sec) * common::kNanosecondsPerSecond +
         static_cast<std::int64_t>(ts.tv_nsec);
#else
  return 0;
#endif
}

}  // namespace mss::pipeline::detail
