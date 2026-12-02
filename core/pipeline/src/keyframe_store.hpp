#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "mss/common/result.hpp"
#include "mss/common/scan_frame.hpp"
#include "mss/common/timestamp.hpp"
#include "mss/common/types.hpp"

namespace mss::pipeline::detail {

/// One stored keyframe (ADR-016): its id, time and the downsampled cloud in l
/// (deskewed to `t`).
struct KeyframeEntry {
  common::KeyId id = 0;
  common::Timestamp t{};
  common::ScanFrame cloud_l;
};

/// No lease (KeyframeStore::add): every evicted entry may be reused at once.
constexpr common::KeyId kNoLease = std::numeric_limits<common::KeyId>::max();

/// ADR-016 keyframe store: a ring of `max_keyframes` entries allocated once; the oldest
/// keyframe is evicted when a new one arrives and the store is full. The map cache is
/// rebuilt from these clouds after a pose correction.
///
/// ADR-033 loop thread lease: entries never move in memory (the ring holds pointers), so a
/// reader on another thread may keep `&at(i).cloud_l` across later add() calls as long as the
/// entry is leased. add() takes the lease as the oldest leased id: an evicted entry with
/// `id >= lease_from` is retired (kept, unchanged) instead of overwritten, and the new keyframe
/// goes to a spare entry (allocated when there is none: one per keyframe added while the lease
/// covers the oldest stored keyframe, which needs map.max_keyframes keyframes during one lease).
/// release_retired() returns the retired entries below the new lease to the spares.
/// Allocation: add() copies with ScanFrame::copy_from and re-reserves an entry (clear()
/// then reserve(cloud.size())) only when its capacity is too small, plus the spare above;
/// otherwise none.
/// Internal to the pipeline. Single-threaded: owned by KeyframeBackend; only the entries a
/// lease covers are read by the loop thread.
class KeyframeStore {
 public:
  /// Throws std::invalid_argument when `max_keyframes == 0`.
  explicit KeyframeStore(std::size_t max_keyframes);

  /// Stores a copy of `cloud_l` as keyframe `id` at `t`. When the store is full the oldest
  /// entry is evicted; it is retired instead of reused when its id is >= `lease_from`.
  /// Errors: "keyframe id not increasing" when `id <=` the newest stored id (nothing
  /// stored).
  common::Status add(common::KeyId id,
                     common::Timestamp t,
                     const common::ScanFrame& cloud_l,
                     common::KeyId lease_from = kNoLease);
  /// Retired entries with id < `lease_from` become spares (their clouds may be overwritten).
  void release_retired(common::KeyId lease_from);

  [[nodiscard]] std::size_t size() const { return size_; }
  [[nodiscard]] std::size_t capacity() const { return slots_.size(); }
  /// Keyframe i, 0 = oldest kept. Precondition: i < size().
  [[nodiscard]] const KeyframeEntry& at(std::size_t i) const {
    return *slots_[(head_ + i) % slots_.size()];
  }
  /// Keyframe `id`, or nullptr when it was evicted or never added. O(log size()).
  [[nodiscard]] const KeyframeEntry* find(common::KeyId id) const;
  /// Keyframes evicted so far.
  [[nodiscard]] std::uint64_t n_evicted() const { return n_evicted_; }
  /// Evicted entries kept for a lease now.
  [[nodiscard]] std::size_t n_retired() const { return retired_.size(); }

 private:
  std::vector<std::unique_ptr<KeyframeEntry>> slots_;
  std::vector<std::unique_ptr<KeyframeEntry>> retired_;  // evicted, still leased
  std::vector<std::unique_ptr<KeyframeEntry>> spare_;    // released, reusable
  std::size_t head_ = 0;                                 // slot of the oldest kept keyframe
  std::size_t size_ = 0;
  std::uint64_t n_evicted_ = 0;
};

}  // namespace mss::pipeline::detail
