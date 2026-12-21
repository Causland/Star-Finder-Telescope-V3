/// @file
/// The simulator's truth channel.

#include "sim/truth_publisher.hpp"

#include "core/axis_id.hpp"

#include <netinet/in.h>

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <format>
#include <iterator>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>

namespace sim
{
namespace
{

/// JSON key of each axis, indexed by `core::AxisId`.
constexpr std::array<std::string_view, core::AXIS_COUNT> AXIS_KEYS{"az", "el", "focus"};

/// Microseconds per second.
constexpr double US_PER_SEC{1e6};

/// Append `"key":value` for a number, `null` when it is not finite.
///
/// @param[in,out] out the text to append to.
/// @param[in] key the key.
/// @param[in] value the value; written in the shortest form that reads back exactly.
void appendNumber(std::string& out, std::string_view key, double value)
{
  if (std::isfinite(value))
  {
    std::format_to(std::back_inserter(out), "\"{}\":{}", key, value);
  }
  else
  {
    std::format_to(std::back_inserter(out), "\"{}\":null", key);
  }
}

/// Append `"key":value` for a flag.
///
/// @param[in,out] out the text to append to.
/// @param[in] key the key.
/// @param[in] value the value, written `true` or `false`.
void appendBool(std::string& out, std::string_view key, bool value)
{
  std::format_to(std::back_inserter(out), "\"{}\":{}", key, value);
}

/// Append `"key":value` for an optional integer or flag, `null` when absent.
///
/// @tparam T `uint32_t` or `bool`.
/// @param[in,out] out the text to append to.
/// @param[in] key the key.
/// @param[in] value the value, or none.
template <typename T>
void appendOptional(std::string& out, std::string_view key, std::optional<T> value)
{
  if (value)
  {
    std::format_to(std::back_inserter(out), "\"{}\":{}", key, *value);
  }
  else
  {
    std::format_to(std::back_inserter(out), "\"{}\":null", key);
  }
}

/// Append one axis's object, `"key":{...}`.
///
/// @param[in,out] out the text to append to.
/// @param[in] key the axis's key.
/// @param[in] axis the axis's truth.
void appendAxis(std::string& out, std::string_view key, const AxisTruth_t& axis)
{
  std::format_to(std::back_inserter(out), "\"{}\":{{", key);
  // One line per AxisTruth_t field; keep them in the struct's order.
  appendNumber(out, "axis_deg", axis.axisDeg);
  out += ',';
  appendNumber(out, "shaft_deg", axis.shaftDeg);
  out += ',';
  appendNumber(out, "shaft_speed_dps", axis.shaftSpeedDps);
  out += ',';
  appendOptional(out, "pulse_us", axis.pulseUs);
  out += ',';
  appendNumber(out, "commanded_speed_dps", axis.commandedSpeedDps);
  out += ',';
  appendBool(out, "low_switch", axis.lowSwitch);
  out += ',';
  appendBool(out, "high_switch", axis.highSwitch);
  out += ',';
  appendOptional(out, "low_switch_stuck", axis.lowSwitchStuck);
  out += ',';
  appendOptional(out, "high_switch_stuck", axis.highSwitchStuck);
  out += ',';
  appendBool(out, "at_low_stop", axis.atLowStop);
  out += ',';
  appendBool(out, "at_high_stop", axis.atHighStop);
  out += ',';
  appendBool(out, "feedback_lost", axis.feedbackLost);
  out += '}';
}

} // namespace

std::string truthJson(const SimTruth_t& truth)
{
  std::string out{std::format("{{\"t_us\":{}", truth.mount.atUs)};
  out += ',';
  appendNumber(out, "tube_az_deg", truth.tubeAzDeg);
  out += ',';
  appendNumber(out, "tube_el_deg", truth.tubeElDeg);
  out += ',';
  appendBool(out, "gps_fix", truth.gpsFix);
  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    out += ',';
    appendAxis(out, AXIS_KEYS.at(axis), truth.mount.axes.at(axis));
  }
  out += '}';
  return out;
}

TruthPublisher::TruthPublisher(const Clock& clock, Mount& mount, const ImuParams_t& imu,
                               SimGpsStream& gps, uint16_t port, double rateHz)
    : m_clock{clock}, m_mount{mount}, m_imu{imu}, m_gps{gps}, m_port{port},
      m_periodUs{static_cast<uint64_t>(std::llround(US_PER_SEC / rateHz))}
{
  assert(port != 0 && rateHz > 0.0 && m_periodUs > 0);
}

TruthPublisher::~TruthPublisher()
{
  stop();
}

std::expected<void, int> TruthPublisher::start()
{
  if (const std::expected<void, int> opened{m_sender.open()}; !opened)
  {
    return std::unexpected{opened.error()};
  }
  m_thread = std::thread{[this] { run(); }};
  return {};
}

void TruthPublisher::stop()
{
  m_stopping.store(true);
  if (m_thread.joinable())
  {
    m_thread.join();
  }
}

/// @details Sends on a fixed schedule of telescope times; when a pass runs late it skips the
/// missed slots rather than sending a burst.
void TruthPublisher::run()
{
  uint64_t nextUs{m_clock.nowUs()};
  while (!m_stopping.load())
  {
    const MountTruth_t mount{m_mount.truth(m_clock.nowUs())};
    const double azDeg{mount.axes.at(core::AZ).axisDeg};
    const double elDeg{mount.axes.at(core::EL).axisDeg};
    const std::string json{truthJson({.mount = mount,
                                      .tubeAzDeg = m_imu.tubeAzimuthDeg(azDeg, elDeg),
                                      .tubeElDeg = m_imu.tubeElevationDeg(azDeg, elDeg),
                                      .gpsFix = m_gps.hasFix()})};
    m_sender.send(INADDR_LOOPBACK, m_port, std::as_bytes(std::span{json}));

    nextUs += m_periodUs;
    if (const uint64_t nowUs{m_clock.nowUs()}; nextUs <= nowUs)
    {
      nextUs = nowUs + m_periodUs;
    }
    std::this_thread::sleep_until(m_clock.at(nextUs));
  }
}

} // namespace sim
