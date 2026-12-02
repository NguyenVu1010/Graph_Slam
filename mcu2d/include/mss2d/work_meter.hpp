#pragma once

#include <cstdint>

namespace mss2d {

/// Time source for a time-bounded backend slice (docs/backend.md section 7), for example a
/// cycle counter on the MCU. Called from the main loop only.
class SliceClock {
 public:
  virtual std::int64_t now_ns() const = 0;

 protected:
  ~SliceClock() = default;
};

/// "No limit" for SliceBudget::max_units.
constexpr std::int64_t kUnlimitedWork = INT64_MAX;

/// Budget of one backend slice: at most `max_units` work units and, with a clock, at most
/// `max_ns` of its time. Work units are deterministic (docs/backend.md section 7), so host
/// runs bounded by units alone are reproducible bit for bit; the clock bound is not.
struct SliceBudget {
  std::int64_t max_units = kUnlimitedWork;  ///< >= 1
  const SliceClock* clock = nullptr;        ///< optional
  std::int64_t max_ns = 0;                  ///< used only with a clock

  static SliceBudget units(std::int64_t n) {
    SliceBudget b;
    b.max_units = n;
    return b;
  }
};

/// Counts the work of one slice. Resumable routines call exhausted() before each atomic chunk
/// and spend() its cost, so a slice overruns its budget by at most one chunk. The first chunk
/// always runs (a slice always makes progress). The clock, if any, is read at most every
/// kClockPollUnits units.
class WorkMeter {
 public:
  static constexpr std::int64_t kClockPollUnits = 1024;

  WorkMeter() = default;  ///< unlimited
  explicit WorkMeter(const SliceBudget& b) : max_units_(b.max_units), clock_(b.clock) {
    if (clock_ != nullptr) {
      deadline_ns_ = clock_->now_ns() + b.max_ns;
    }
  }

  void spend(std::int64_t units) { used_ += units; }
  std::int64_t used() const { return used_; }

  bool exhausted() {
    if (used_ == 0) {
      return false;
    }
    if (used_ >= max_units_) {
      return true;
    }
    if (clock_ != nullptr && used_ - polled_at_ >= kClockPollUnits) {
      polled_at_ = used_;
      late_ = clock_->now_ns() >= deadline_ns_;
    }
    return late_;
  }

 private:
  std::int64_t max_units_ = kUnlimitedWork;
  const SliceClock* clock_ = nullptr;
  std::int64_t deadline_ns_ = 0;
  std::int64_t used_ = 0;
  std::int64_t polled_at_ = 0;
  bool late_ = false;
};

}  // namespace mss2d
