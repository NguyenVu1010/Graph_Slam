#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>

namespace mss::pipeline::detail {

/// Percentiles of a wall-time series (ms), for Estimator::Stats (ADR-033 decision 7).
struct LatencySummary {
  double p50_ms = 0.0;
  double p95_ms = 0.0;
  double max_ms = 0.0;  ///< over every sample since construction
  std::uint64_t n = 0;  ///< samples since construction
};

/// A ring of the most recent kSamples durations (ms) plus the all-time max and count. add() from
/// any thread (the backend or loop thread), summary() from another (Estimator::stats() on the
/// front-end): both take the internal mutex, held for one store, or one copy. Percentiles are
/// nearest-rank on the stored samples, as Estimator::stats() does for push_scan. Diagnostics
/// only: never part of an estimate. No allocation.
class LatencyRecorder {
 public:
  static constexpr std::size_t kSamples = 4096;

  void add(double ms) {
    const std::lock_guard<std::mutex> lock(m_);
    ring_[next_] = ms;
    next_ = (next_ + 1) % kSamples;
    stored_ = std::min(stored_ + 1, kSamples);
    max_ms_ = std::max(max_ms_, ms);
    ++n_;
  }

  /// Off the hot path: copies the stored samples (32 KB on the stack) and selects in the copy.
  [[nodiscard]] LatencySummary summary() const {
    std::array<double, kSamples> v{};
    LatencySummary out;
    std::size_t n = 0;
    {
      const std::lock_guard<std::mutex> lock(m_);
      n = stored_;
      std::copy(ring_.begin(), ring_.begin() + static_cast<std::ptrdiff_t>(n), v.begin());
      out.max_ms = max_ms_;
      out.n = n_;
    }
    if (n == 0) {
      return out;
    }
    out.p50_ms = nearest_rank(v, n, 50);
    out.p95_ms = nearest_rank(v, n, 95);
    return out;
  }

 private:
  // v[ceil(pct / 100 * n) - 1] of the sorted first n values (nth_element: reorders v).
  static double nearest_rank(std::array<double, kSamples>& v, std::size_t n, std::size_t pct) {
    constexpr std::size_t kPercent = 100;
    const std::size_t rank = (pct * n + kPercent - 1) / kPercent;  // >= 1 for n >= 1
    const auto nth = v.begin() + static_cast<std::ptrdiff_t>(rank - 1);
    std::nth_element(v.begin(), nth, v.begin() + static_cast<std::ptrdiff_t>(n));
    return *nth;
  }

  mutable std::mutex m_;
  std::array<double, kSamples> ring_{};
  std::size_t next_ = 0;
  std::size_t stored_ = 0;
  double max_ms_ = 0.0;
  std::uint64_t n_ = 0;
};

}  // namespace mss::pipeline::detail
