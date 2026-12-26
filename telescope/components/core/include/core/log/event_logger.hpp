/// @file
/// Event logger: detects state changes and turns them into log lines.

#pragma once

#include "core/axis_id.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/gps/gps.hpp"
#include "core/link_state.hpp"
#include "core/log/log_line.hpp"
#include "core/supervisor/safety_supervisor.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace core
{

/// What happened.
enum class EventKind : uint8_t
{
  MODE_CHANGED,      ///< The mode is now `mode`.
  FAULT_RAISED,      ///< A fault was latched: `faultKind`, and `axis` when it has one.
  FAULT_CLEARED,     ///< The fault was cleared.
  LIMIT_HIT,         ///< A limit switch became active: `axis`, `high`.
  LIMIT_RELEASED,    ///< A limit switch became inactive: `axis`, `high`.
  IMU_IMPLAUSIBLE,   ///< The IMU became implausible.
  IMU_PLAUSIBLE,     ///< The IMU became plausible.
  OVERRUNS,          ///< Control ticks overran; `count` is the total since boot.
  GPS_FIX_LOST,      ///< The GPS fix was lost.
  GPS_FIX_REGAINED,  ///< The GPS has a fix again.
  CONFIG_DEFAULTS,   ///< The boot config is the defaults; `configSource` says why.
  CONFIG_FROM_STORE, ///< The boot config was loaded from storage.
  LINK_CONNECTED,    ///< A command client connected.
  LINK_SILENT,       ///< The command client went silent.
};

/// One detected event, compact enough to record from the control tick. Fields beyond `nowUs`
/// and `kind` are meaningful only for the kinds that name them.
struct EventRecord_t
{
  uint64_t nowUs{};                                ///< Telescope time of the event, in µs.
  EventKind kind{EventKind::MODE_CHANGED};         ///< What happened.
  Mode mode{Mode::HOLD};                           ///< `MODE_CHANGED`: the new mode.
  FaultKind faultKind{FaultKind::FEEDBACK_LOST};   ///< `FAULT_RAISED`: the cause.
  std::optional<AxisId> axis = std::nullopt;       ///< Fault or limit axis, if any.
  bool high{};                                     ///< Limit events: the high switch, not low.
  ConfigSource configSource{ConfigSource::STORED}; ///< `CONFIG_DEFAULTS`: why.
  uint32_t count{};                                ///< `OVERRUNS`: total overruns.
};

/// Events a detector holds before it drops the oldest.
inline constexpr std::size_t EVENT_RING_CAPACITY{32};

/// A lock-free ring of events for one producer thread and one consumer thread. When full the
/// producer drops the oldest event and counts it.
class EventRing
{
public:
  /// Record an event; producer thread only. Never blocks.
  ///
  /// @param[in] record the event.
  void push(const EventRecord_t& record);

  /// Take the oldest events; consumer thread only.
  ///
  /// @param[out] out where to put them, oldest first.
  /// @return how many were written.
  std::size_t drain(std::span<EventRecord_t> out);

  /// Events dropped because the ring was full.
  ///
  /// @return the count since construction.
  [[nodiscard]] uint32_t dropped() const;

private:
  static constexpr std::size_t WORDS{5}; ///< 32-bit words in one packed event.
  static constexpr uint32_t MASK{
      static_cast<uint32_t>(EVENT_RING_CAPACITY - 1)}; ///< Index to slot.
  static_assert((EVENT_RING_CAPACITY & (EVENT_RING_CAPACITY - 1)) == 0, "power of two");

  /// A slot is plain 32-bit atomic words, so a producer overwrite racing a consumer read is
  /// not a data race; the consumer discards such a read (its claim of the slot fails).
  std::array<std::array<std::atomic<uint32_t>, WORDS>, EVENT_RING_CAPACITY> m_slots{};
  std::atomic<uint32_t> m_head{0};    ///< Next index to write; producer only writes.
  std::atomic<uint32_t> m_tail{0};    ///< Next index to read; either side advances it.
  std::atomic<uint32_t> m_dropped{0}; ///< Events dropped; producer only writes.
};

/// A queue of events for one thread. When full it drops the oldest event and counts it.
class EventQueue
{
public:
  /// Record an event.
  ///
  /// @param[in] record the event.
  void push(const EventRecord_t& record);

  /// Take the oldest events.
  ///
  /// @param[out] out where to put them, oldest first.
  /// @return how many were written.
  std::size_t drain(std::span<EventRecord_t> out);

  /// Events dropped because the queue was full.
  ///
  /// @return the count since construction.
  [[nodiscard]] uint32_t dropped() const { return m_dropped; }

private:
  std::array<EventRecord_t, EVENT_RING_CAPACITY> m_events; ///< Ring of waiting events.
  std::size_t m_head{};                                    ///< Index of the oldest event.
  std::size_t m_count{};                                   ///< Events waiting.
  uint32_t m_dropped{};                                    ///< Events dropped.
};

/// Detects events from the control snapshot with cheap compares, on the control task.
///
/// The first snapshot records only the current mode; later ones record changes against the
/// previous one. Never formats text.
class TickEventDetector
{
public:
  /// Compare a snapshot with the previous one and record what changed. Control task only.
  ///
  /// @param[in] snapshot the tick's snapshot.
  void observe(const ControlSnapshot_t& snapshot);

  /// Take recorded events, oldest first. Network task only.
  ///
  /// @param[out] out where to put them.
  /// @return how many were written.
  std::size_t drain(std::span<EventRecord_t> out) { return m_ring.drain(out); }

  /// Events lost to a full ring.
  ///
  /// @return the count.
  [[nodiscard]] uint32_t dropped() const { return m_ring.dropped(); }

private:
  EventRing m_ring;                     ///< Events not drained yet; the network task drains it.
  bool m_seen{};                        ///< A snapshot has been observed.
  Mode m_mode{Mode::HOLD};              ///< Mode of the previous snapshot.
  std::optional<FaultReason_t> m_fault; ///< Fault of the previous snapshot.
  /// Rate limiter for one flapping input (a limit switch side or IMU plausibility).
  struct ChangeGate_t
  {
    bool raw{};            ///< Value in the previous snapshot.
    bool reported{};       ///< Value the last event reported.
    bool seen{};           ///< An event was recorded.
    uint64_t lastUs{};     ///< Time of the last event.
    uint32_t suppressed{}; ///< Changes since the last event.
  };
  static constexpr std::size_t GATE_COUNT{(AXIS_COUNT * 2) + 1}; ///< Limits, then IMU.
  std::array<ChangeGate_t, GATE_COUNT> m_gates{};                ///< One per input, limits first.
  /// Update a gate; return the changes it suppressed when an event for `value` is due now.
  ///
  /// @param[in,out] gate the gate of the value.
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] value the value now.
  static std::optional<uint32_t> gateDue(ChangeGate_t& gate, uint64_t nowUs, bool value);
  uint32_t m_overrunsLogged{};     ///< Overruns already recorded.
  uint64_t m_lastOverrunEventUs{}; ///< Time of the last overrun record.
  bool m_overrunEventSeen{};       ///< An overrun was recorded.
};

/// Detects link, GPS and boot-config events, on the network task.
class NetworkEventDetector
{
public:
  /// Record link and GPS changes. The first call sets the GPS baseline without an event; the
  /// link starts out `DISCONNECTED`, so a first `CONNECTED` is an event.
  ///
  /// @param[in] nowUs telescope time, in µs.
  /// @param[in] link the link state.
  /// @param[in] fix the GPS fix, or none.
  void observe(uint64_t nowUs, LinkState link, const std::optional<GpsFix_t>& fix);

  /// Remember where the boot config came from. Nothing is logged now, since no client can be
  /// connected yet; `observe` records it right after each `LINK_CONNECTED`.
  ///
  /// @param[in] config the config snapshot.
  void bootConfig(const ConfigSnapshot_t& config);

  /// Take recorded events, oldest first.
  ///
  /// @param[out] out where to put them.
  /// @return how many were written.
  std::size_t drain(std::span<EventRecord_t> out) { return m_events.drain(out); }

  /// Events lost to a full queue.
  ///
  /// @return the count.
  [[nodiscard]] uint32_t dropped() const { return m_events.dropped(); }

private:
  /// Record the boot config line, if `bootConfig` ran.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  void pushBootConfig(uint64_t nowUs);

  EventQueue m_events;                       ///< Events not drained yet.
  LinkState m_link{LinkState::DISCONNECTED}; ///< Previous link state.
  bool m_gpsSeen{};                          ///< A GPS observation has been made.
  bool m_hasFix{};                           ///< Previous fix state.
  std::optional<ConfigSource> m_bootSource;  ///< Boot config source, once `bootConfig` ran.
};

/// Format an event as `L (ms) event: text`, at its level.
///
/// @param[in] record the event.
/// @return the log line; the text starts with the level letter.
[[nodiscard]] LogLine_t formatEvent(const EventRecord_t& record);

} // namespace core
