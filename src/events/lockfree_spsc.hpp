#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace iae {

// Strictly lock-free, wait-free bounded Single-Producer Single-Consumer ring buffer.
// Capacity must be a power of two. Zero heap allocations after construction.
template <typename T, size_t Capacity>
class LockFreeSpscQueue {
  static_assert((Capacity >= 2) && ((Capacity & (Capacity - 1)) == 0),
                "LockFreeSpscQueue capacity must be a power of two");

 public:
  LockFreeSpscQueue() = default;

  LockFreeSpscQueue(const LockFreeSpscQueue&) = delete;
  LockFreeSpscQueue& operator=(const LockFreeSpscQueue&) = delete;

  bool try_push(const T& item) noexcept {
    const size_t head = head_.load(std::memory_order_relaxed);
    const size_t next = (head + 1) & kMask;
    if (next == tail_.load(std::memory_order_acquire)) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    buffer_[head] = item;
    head_.store(next, std::memory_order_release);
    return true;
  }

  bool try_pop(T& out) noexcept {
    const size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;
    }
    out = buffer_[tail];
    tail_.store((tail + 1) & kMask, std::memory_order_release);
    return true;
  }

  size_t approx_size() const noexcept {
    const size_t head = head_.load(std::memory_order_acquire);
    const size_t tail = tail_.load(std::memory_order_acquire);
    return (head - tail) & kMask;
  }

  uint64_t dropped_count() const noexcept {
    return dropped_.load(std::memory_order_relaxed);
  }

  void clear() noexcept {
    tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
  }

  static constexpr size_t capacity() noexcept { return Capacity - 1; }

 private:
  static constexpr size_t kMask = Capacity - 1;
  alignas(64) std::atomic<size_t> head_{0};
  alignas(64) std::atomic<size_t> tail_{0};
  alignas(64) std::atomic<uint64_t> dropped_{0};
  std::array<T, Capacity> buffer_{};
};

}  // namespace iae
