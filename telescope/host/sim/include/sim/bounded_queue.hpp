/// @file
/// A fixed-capacity queue between two threads, standing in for a FreeRTOS queue.

#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <optional>

namespace sim
{

/// A first-in, first-out queue of at most `CAPACITY` values, safe between threads.
///
/// Like the FreeRTOS queues the ESP32 runtime uses: pushing never blocks, and popping can wait
/// up to a timeout. No heap after construction.
///
/// @tparam T the value type; copyable.
/// @tparam CAPACITY the most values held at once.
template <typename T, std::size_t CAPACITY>
class BoundedQueue
{
public:
  BoundedQueue() = default;
  BoundedQueue(const BoundedQueue&) = delete;
  BoundedQueue& operator=(const BoundedQueue&) = delete;
  BoundedQueue(BoundedQueue&&) = delete;
  BoundedQueue& operator=(BoundedQueue&&) = delete;
  ~BoundedQueue() = default;

  /// Add a value at the back, without waiting.
  ///
  /// @param[in] value the value.
  ///
  /// @return true if added; false if the queue is full.
  [[nodiscard]] bool tryPush(const T& value)
  {
    {
      const std::scoped_lock lock{m_mutex};
      if (m_count == CAPACITY)
      {
        return false;
      }
      m_items.at((m_head + m_count) % CAPACITY) = value;
      ++m_count;
    }
    m_ready.notify_one();
    return true;
  }

  /// Take the value at the front, without waiting.
  ///
  /// @return the value, or none if the queue is empty.
  [[nodiscard]] std::optional<T> tryPop()
  {
    const std::scoped_lock lock{m_mutex};
    return popLocked();
  }

  /// Take the value at the front, waiting up to a timeout for one to arrive.
  ///
  /// @param[in] timeout the longest wait.
  ///
  /// @return the value, or none if the queue stayed empty.
  [[nodiscard]] std::optional<T> popFor(std::chrono::milliseconds timeout)
  {
    std::unique_lock lock{m_mutex};
    m_ready.wait_for(lock, timeout, [this] { return m_count > 0; });
    return popLocked();
  }

private:
  /// @return the front value, removed, or none; the caller holds `m_mutex`.
  std::optional<T> popLocked()
  {
    if (m_count == 0)
    {
      return std::nullopt;
    }
    std::optional<T> value{m_items.at(m_head)};
    m_head = (m_head + 1) % CAPACITY;
    --m_count;
    return value;
  }

  std::mutex m_mutex;                ///< Guards every other member.
  std::condition_variable m_ready;   ///< Signalled when a value is added.
  std::array<T, CAPACITY> m_items{}; ///< Ring buffer of values.
  std::size_t m_head{};              ///< Index of the front value.
  std::size_t m_count{};             ///< Values held.
};

} // namespace sim
