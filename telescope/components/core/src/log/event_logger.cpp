/// @file
/// Event detection, the event queues, and event line formatting.

#include "core/log/event_logger.hpp"

#include <algorithm>
#include <charconv>
#include <iterator>
#include <span>
#include <string_view>

namespace core
{

namespace
{

/// Least time between two overrun events, in µs; overruns in between are folded into the next.
constexpr uint64_t OVERRUN_EVENT_INTERVAL_US{1'000'000};

/// Least time between two events from one limit switch side or the IMU, in µs.
constexpr uint64_t CHANGE_EVENT_INTERVAL_US{1'000'000};

constexpr uint32_t NO_AXIS{0xFFU};

uint32_t packAxis(const std::optional<AxisId>& axis)
{
  return axis.has_value() ? static_cast<uint32_t>(*axis) : NO_AXIS;
}

std::string_view modeName(Mode mode)
{
  switch (mode)
  {
  case Mode::HOLD:
    return "Hold";
  case Mode::MANUAL:
    return "Manual";
  case Mode::TRAJECTORY:
    return "Trajectory";
  case Mode::FAULT:
    return "Fault";
  case Mode::UPDATING:
    return "Updating";
  }
  return "unknown";
}

std::string_view faultName(FaultKind kind)
{
  switch (kind)
  {
  case FaultKind::FEEDBACK_LOST:
    return "feedback lost";
  case FaultKind::IMU_IMPLAUSIBLE:
    return "IMU implausible";
  case FaultKind::LIMIT_SWITCH_STUCK:
    return "limit switch stuck";
  }
  return "unknown";
}

std::string_view axisName(AxisId axis)
{
  switch (axis)
  {
  case AxisId::AZ:
    return "AZ";
  case AxisId::EL:
    return "EL";
  case AxisId::FOCUS:
    return "FOCUS";
  }
  return "unknown";
}

/// Builds text in a fixed buffer; anything past its end is cut (the line is truncated later).
class TextBuilder
{
public:
  TextBuilder& add(std::string_view text)
  {
    const std::size_t room{m_buffer.size() - m_length};
    const std::size_t take{std::min(text.size(), room)};
    std::ranges::copy_n(text.begin(), static_cast<std::ptrdiff_t>(take),
                        std::span{m_buffer}.subspan(m_length, take).begin());
    m_length += take;
    return *this;
  }

  TextBuilder& add(uint64_t value)
  {
    std::array<char, 20> digits{};
    const auto result{std::to_chars(digits.begin(), digits.end(), value)};
    return add(std::string_view{
        digits.data(), static_cast<std::size_t>(std::distance(digits.data(), result.ptr))});
  }

  [[nodiscard]] std::string_view view() const { return {m_buffer.data(), m_length}; }

private:
  std::array<char, LOG_TEXT_MAX> m_buffer{};
  std::size_t m_length{};
};

LogLevel levelOf(EventKind kind)
{
  switch (kind)
  {
  case EventKind::FAULT_RAISED:
    return LogLevel::ERROR;
  case EventKind::LIMIT_HIT:
  case EventKind::IMU_IMPLAUSIBLE:
  case EventKind::GPS_FIX_LOST:
  case EventKind::CONFIG_DEFAULTS:
  case EventKind::LINK_SILENT:
  case EventKind::OVERRUNS:
    return LogLevel::WARN;
  case EventKind::MODE_CHANGED:
  case EventKind::FAULT_CLEARED:
  case EventKind::LIMIT_RELEASED:
  case EventKind::IMU_PLAUSIBLE:
  case EventKind::GPS_FIX_REGAINED:
  case EventKind::CONFIG_FROM_STORE:
  case EventKind::LINK_CONNECTED:
    return LogLevel::INFO;
  }
  return LogLevel::INFO;
}

void addSuppressed(TextBuilder& text, const EventRecord_t& record)
{
  if (record.count > 0)
  {
    text.add(" (").add(record.count).add(" changes suppressed)");
  }
}

void addLimit(TextBuilder& text, const EventRecord_t& record)
{
  text.add(record.axis.has_value() ? axisName(*record.axis) : std::string_view{"?"})
      .add(record.high ? " high" : " low");
  addSuppressed(text, record);
}

void eventText(TextBuilder& text, const EventRecord_t& record)
{
  switch (record.kind)
  {
  case EventKind::MODE_CHANGED:
    text.add("mode ").add(modeName(record.mode));
    break;
  case EventKind::FAULT_RAISED:
    text.add("fault raised: ").add(faultName(record.faultKind));
    if (record.axis.has_value())
    {
      text.add(" on ").add(axisName(*record.axis));
    }
    break;
  case EventKind::FAULT_CLEARED:
    text.add("fault cleared");
    break;
  case EventKind::LIMIT_HIT:
    text.add("limit hit: ");
    addLimit(text, record);
    break;
  case EventKind::LIMIT_RELEASED:
    text.add("limit released: ");
    addLimit(text, record);
    break;
  case EventKind::IMU_IMPLAUSIBLE:
    text.add("IMU implausible");
    addSuppressed(text, record);
    break;
  case EventKind::IMU_PLAUSIBLE:
    text.add("IMU plausible");
    addSuppressed(text, record);
    break;
  case EventKind::OVERRUNS:
    text.add("control overruns: ").add(record.count).add(" total");
    break;
  case EventKind::GPS_FIX_LOST:
    text.add("GPS fix lost");
    break;
  case EventKind::GPS_FIX_REGAINED:
    text.add("GPS fix regained");
    break;
  case EventKind::CONFIG_DEFAULTS:
    text.add("config on defaults: ").add(sourceName(record.configSource));
    break;
  case EventKind::CONFIG_FROM_STORE:
    text.add("config from storage");
    break;
  case EventKind::LINK_CONNECTED:
    text.add("link connected");
    break;
  case EventKind::LINK_SILENT:
    text.add("link silent");
    break;
  }
}

} // namespace

void EventRing::push(const EventRecord_t& record)
{
  const uint32_t head{m_head.load(std::memory_order_relaxed)};
  // Full: drop the oldest by advancing the tail. The consumer may claim it first, which frees
  // the slot just as well.
  uint32_t tail{m_tail.load(std::memory_order_acquire)};
  while (head - tail >= EVENT_RING_CAPACITY)
  {
    if (m_tail.compare_exchange_weak(tail, tail + 1, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      m_dropped.fetch_add(1, std::memory_order_relaxed);
      break;
    }
  }
  auto& slot{m_slots.at(head & MASK)};
  slot.at(0).store(static_cast<uint32_t>(record.nowUs), std::memory_order_relaxed);
  slot.at(1).store(static_cast<uint32_t>(record.nowUs >> 32U), std::memory_order_relaxed);
  slot.at(2).store(static_cast<uint32_t>(record.kind) | (static_cast<uint32_t>(record.mode) << 8U) |
                       (static_cast<uint32_t>(record.faultKind) << 16U) |
                       (packAxis(record.axis) << 24U),
                   std::memory_order_relaxed);
  slot.at(3).store(static_cast<uint32_t>(record.configSource) | (record.high ? 0x100U : 0U),
                   std::memory_order_relaxed);
  slot.at(4).store(record.count, std::memory_order_relaxed);
  m_head.store(head + 1, std::memory_order_release);
}

std::size_t EventRing::drain(std::span<EventRecord_t> out)
{
  std::size_t written{};
  while (written < out.size())
  {
    uint32_t tail{m_tail.load(std::memory_order_acquire)};
    if (tail == m_head.load(std::memory_order_acquire))
    {
      break;
    }
    const auto& slot{m_slots.at(tail & MASK)};
    std::array<uint32_t, WORDS> words{};
    for (std::size_t i{}; i < WORDS; ++i)
    {
      words.at(i) = slot.at(i).load(std::memory_order_relaxed);
    }
    // Claiming the slot proves the producer had not dropped (and so not rewritten) it.
    if (!m_tail.compare_exchange_strong(tail, tail + 1, std::memory_order_acq_rel,
                                        std::memory_order_acquire))
    {
      continue;
    }
    EventRecord_t& record{out[written++]};
    record.nowUs = static_cast<uint64_t>(words.at(0)) | (static_cast<uint64_t>(words.at(1)) << 32U);
    record.kind = static_cast<EventKind>(words.at(2) & 0xFFU);
    record.mode = static_cast<Mode>((words.at(2) >> 8U) & 0xFFU);
    record.faultKind = static_cast<FaultKind>((words.at(2) >> 16U) & 0xFFU);
    const uint32_t axis{words.at(2) >> 24U};
    record.axis = axis == NO_AXIS ? std::nullopt : std::optional<AxisId>{static_cast<AxisId>(axis)};
    record.configSource = static_cast<ConfigSource>(words.at(3) & 0xFFU);
    record.high = (words.at(3) & 0x100U) != 0U;
    record.count = words.at(4);
  }
  return written;
}

uint32_t EventRing::dropped() const
{
  return m_dropped.load(std::memory_order_relaxed);
}

void EventQueue::push(const EventRecord_t& record)
{
  if (m_count == m_events.size())
  {
    m_head = (m_head + 1) % m_events.size();
    --m_count;
    ++m_dropped;
  }
  m_events.at((m_head + m_count) % m_events.size()) = record;
  ++m_count;
}

std::size_t EventQueue::drain(std::span<EventRecord_t> out)
{
  const std::size_t written{std::min(out.size(), m_count)};
  for (EventRecord_t& record : out.first(written))
  {
    record = m_events.at(m_head);
    m_head = (m_head + 1) % m_events.size();
  }
  m_count -= written;
  return written;
}

std::optional<uint32_t> TickEventDetector::gateDue(ChangeGate_t& gate, uint64_t nowUs, bool value)
{
  if (value != gate.raw)
  {
    gate.raw = value;
    ++gate.suppressed; // every change counts; an event reports all but its own
  }
  if (value == gate.reported)
  {
    // Back to the reported value: nothing to report; the changes stay counted for the next event.
    return std::nullopt;
  }
  if (gate.seen && nowUs - gate.lastUs < CHANGE_EVENT_INTERVAL_US)
  {
    return std::nullopt; // held until the window ends, then the settled state is reported
  }
  const uint32_t suppressed{gate.suppressed > 0 ? gate.suppressed - 1
                                                : 0}; // the reported change is not suppressed
  gate.suppressed = 0;
  gate.reported = value;
  gate.seen = true;
  gate.lastUs = nowUs;
  return suppressed;
}

void TickEventDetector::observe(const ControlSnapshot_t& snapshot)
{
  const uint64_t nowUs{snapshot.nowUs};
  const Mode mode{snapshot.supervisor.mode};
  const auto& fault{snapshot.supervisor.faultReason};

  if (!m_seen)
  {
    // Baseline: only the current mode is news.
    m_ring.push({.nowUs = nowUs, .kind = EventKind::MODE_CHANGED, .mode = mode});
    m_seen = true;
    m_overrunsLogged = snapshot.overruns;
    for (std::size_t i{}; i < AXIS_COUNT; ++i)
    {
      m_gates.at(i * 2) = {.raw = snapshot.axes.at(i).limitLow,
                           .reported = snapshot.axes.at(i).limitLow};
      m_gates.at((i * 2) + 1) = {.raw = snapshot.axes.at(i).limitHigh,
                                 .reported = snapshot.axes.at(i).limitHigh};
    }
    m_gates.at(GATE_COUNT - 1) = {.raw = snapshot.imu.plausible,
                                  .reported = snapshot.imu.plausible};
  }
  else
  {
    if (mode != m_mode)
    {
      m_ring.push({.nowUs = nowUs, .kind = EventKind::MODE_CHANGED, .mode = mode});
    }
    if (fault != m_fault)
    {
      if (m_fault.has_value())
      {
        m_ring.push({.nowUs = nowUs, .kind = EventKind::FAULT_CLEARED});
      }
      if (fault.has_value())
      {
        m_ring.push({.nowUs = nowUs,
                     .kind = EventKind::FAULT_RAISED,
                     .faultKind = fault->kind,
                     .axis = fault->axis});
      }
    }
    for (std::size_t i{}; i < AXIS_COUNT; ++i)
    {
      const std::array<bool, 2> now{snapshot.axes.at(i).limitLow, snapshot.axes.at(i).limitHigh};
      for (std::size_t side{}; side < 2; ++side)
      {
        ChangeGate_t& gate{m_gates.at((i * 2) + side)};
        if (const auto suppressed{gateDue(gate, nowUs, now.at(side))})
        {
          m_ring.push({.nowUs = nowUs,
                       .kind = now.at(side) ? EventKind::LIMIT_HIT : EventKind::LIMIT_RELEASED,
                       .axis = static_cast<AxisId>(i),
                       .high = side == 1,
                       .count = *suppressed});
        }
      }
    }
    {
      ChangeGate_t& gate{m_gates.at(GATE_COUNT - 1)};
      if (const auto suppressed{gateDue(gate, nowUs, snapshot.imu.plausible)})
      {
        m_ring.push(
            {.nowUs = nowUs,
             .kind = snapshot.imu.plausible ? EventKind::IMU_PLAUSIBLE : EventKind::IMU_IMPLAUSIBLE,
             .count = *suppressed});
      }
    }
    if (snapshot.overruns > m_overrunsLogged &&
        (!m_overrunEventSeen || nowUs - m_lastOverrunEventUs >= OVERRUN_EVENT_INTERVAL_US))
    {
      m_ring.push({.nowUs = nowUs, .kind = EventKind::OVERRUNS, .count = snapshot.overruns});
      m_overrunsLogged = snapshot.overruns;
      m_lastOverrunEventUs = nowUs;
      m_overrunEventSeen = true;
    }
  }

  m_mode = mode;
  m_fault = fault;
}

void NetworkEventDetector::observe(uint64_t nowUs, LinkState link,
                                   const std::optional<GpsFix_t>& fix)
{
  if (link != m_link)
  {
    if (link == LinkState::CONNECTED)
    {
      m_events.push({.nowUs = nowUs, .kind = EventKind::LINK_CONNECTED});
      pushBootConfig(nowUs);
    }
    else if (link == LinkState::SILENT)
    {
      m_events.push({.nowUs = nowUs, .kind = EventKind::LINK_SILENT});
    }
    m_link = link;
  }
  const bool hasFix{fix.has_value()};
  if (m_gpsSeen && hasFix != m_hasFix)
  {
    m_events.push(
        {.nowUs = nowUs, .kind = hasFix ? EventKind::GPS_FIX_REGAINED : EventKind::GPS_FIX_LOST});
  }
  m_gpsSeen = true;
  m_hasFix = hasFix;
}

void NetworkEventDetector::bootConfig(const ConfigSnapshot_t& config)
{
  m_bootSource = config.source;
}

void NetworkEventDetector::pushBootConfig(uint64_t nowUs)
{
  if (!m_bootSource)
  {
    return;
  }
  if (*m_bootSource == ConfigSource::STORED)
  {
    m_events.push({.nowUs = nowUs, .kind = EventKind::CONFIG_FROM_STORE});
  }
  else
  {
    m_events.push(
        {.nowUs = nowUs, .kind = EventKind::CONFIG_DEFAULTS, .configSource = *m_bootSource});
  }
}

LogLine_t formatEvent(const EventRecord_t& record)
{
  const LogLevel level{levelOf(record.kind)};
  TextBuilder text;
  const std::array<char, 2> head{levelLetter(level), ' '};
  text.add(std::string_view{head.data(), head.size()})
      .add("(")
      .add(record.nowUs / 1000U)
      .add(") event: ");
  eventText(text, record);
  return makeLogLine(level, text.view());
}

} // namespace core
