/// @file
/// The simulated GPS receiver: NMEA sentences on a serial line.

#pragma once

#include "core/hw/byte_stream.hpp"
#include "sim/clock.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <span>
#include <string>

namespace sim
{

/// The simulated receiver and where it is.
struct GpsParams_t
{
  double latDeg{};                 ///< Latitude, north positive, in degrees.
  double lonDeg{};                 ///< Longitude, east positive, in degrees.
  double altM{};                   ///< Altitude above mean sea level, in m.
  uint64_t timeToFixUs{5'000'000}; ///< Telescope time of the first fix, in µs.
  bool neverFix{};                 ///< The receiver never gets a fix.
  uint32_t baud{9600};             ///< Line rate, 8N1, in bit/s: the BN-180's default.
  std::size_t rxBufferBytes{1024}; ///< Receive buffer; bytes arriving when full are lost.
};

/// The receiver's output over time, as the UART receive buffer holds it. Not thread-safe.
///
/// At the start of every UTC second the receiver sends a GGA then an RMC sentence for that
/// second (talker `GN`, as a u-blox M8 like the BN-180's does). Until the fix they report no
/// fix, with the time but no position (RMC status `V`, GGA quality 0), as a receiver that
/// knows the time but has no position does. The bytes arrive one at a time at the line rate.
class GpsModel
{
public:
  /// @param[in] params the receiver.
  /// @param[in] utcAtZeroUnixMs UTC at telescope time 0, as Unix time, in ms.
  GpsModel(const GpsParams_t& params, int64_t utcAtZeroUnixMs);

  /// Take the bytes that have arrived by a time, up to the buffer's size.
  ///
  /// @param[in] nowUs the telescope time, in µs; earlier than a previous call's is taken as
  ///            that.
  /// @param[out] out the buffer to fill from its start.
  ///
  /// @return the number of bytes copied.
  [[nodiscard]] std::size_t read(uint64_t nowUs, std::span<std::byte> out);

  /// @param[in] utcUnixSec a UTC second, as Unix time.
  /// @param[in] fixed whether the receiver has a fix then.
  /// @return the sentences sent at the start of that second, with line ends.
  [[nodiscard]] std::string sentences(int64_t utcUnixSec, bool fixed) const;

  /// Turn the receiver's fix off or back on from now on, as `GpsParams_t::neverFix` does: the
  /// next second's sentences report it (a fix also needs the time to fix to have passed).
  ///
  /// @param[in] enabled false for no fix from now on, true to allow it again.
  void setFixEnabled(bool enabled);

  /// @param[in] nowUs a telescope time, in µs.
  /// @return whether sentences sent at that time report a fix.
  [[nodiscard]] bool fixedAt(uint64_t nowUs) const;

private:
  /// Move every byte that has arrived by a time into the receive buffer.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  void advance(uint64_t nowUs);

  /// @param[in] utcUnixSec a UTC second, as Unix time.
  /// @return the telescope time at which that second starts, in µs, or 0 if before time 0.
  [[nodiscard]] uint64_t startUs(int64_t utcUnixSec) const;

  GpsParams_t m_params;      ///< The receiver.
  int64_t m_utcAtZeroUnixMs; ///< UTC at telescope time 0, in Unix ms.
  int64_t m_nextSec;         ///< The next UTC second whose sentences have not begun, Unix s.
  std::string m_burst;       ///< The sentences being sent.
  uint64_t m_burstStartUs{}; ///< When their first byte began, in telescope µs.
  std::size_t m_sent{};      ///< Bytes of `m_burst` already moved to `m_rx`.
  std::deque<char> m_rx;     ///< The receive buffer.
  uint64_t m_lastUs{};       ///< The latest time read at, in telescope µs.
};

/// The GPS receiver's serial line, at the telescope clock's time. Thread-safe.
class SimGpsStream final : public core::ByteStream
{
public:
  /// @param[in] clock the telescope clock; must outlive the stream.
  /// @param[in] params the receiver. UTC is the host's system clock.
  SimGpsStream(const Clock& clock, const GpsParams_t& params);

  /// @copydoc core::ByteStream::read
  [[nodiscard]] std::size_t read(std::span<std::byte> out) override;

  /// @copydoc GpsModel::setFixEnabled
  void setFixEnabled(bool enabled);

  /// @return whether the receiver has a fix now: sentences sent from now on report one.
  [[nodiscard]] bool hasFix();

private:
  const Clock& m_clock; ///< Telescope time.
  std::mutex m_mutex;   ///< Guards `m_model`.
  GpsModel m_model;     ///< The receiver.
};

} // namespace sim
