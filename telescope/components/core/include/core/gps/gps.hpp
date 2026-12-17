/// @file
/// The GPS component: the telescope's position and UTC from the receiver, while fresh.

#pragma once

#include "core/gps/nmea.hpp"
#include "core/hw/byte_stream.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace core
{

/// Most bytes one `Gps::step` reads.
inline constexpr std::size_t MAX_GPS_BYTES_PER_STEP{256};

/// The GPS's configuration section.
struct GpsConfig_t
{
  uint64_t staleTimeoutUs{}; ///< A fix is reported for this long after it was received, in µs.
};

/// Position and UTC of one second, as the receiver reported them.
struct GpsFix_t
{
  double latDeg{};     ///< Latitude, north positive, in degrees.
  double lonDeg{};     ///< Longitude, east positive, in degrees.
  double altM{};       ///< Altitude above mean sea level, in m.
  int64_t utcUnixMs{}; ///< UTC of the fix as Unix time, in ms.
  uint64_t ageUs{};    ///< Telescope time since the fix was received, in µs.
};

/// Reads the GPS receiver and keeps its last fix until it is too old.
///
/// Runs outside the control tick. The telescope itself uses neither the position nor UTC; both
/// are for the ground station.
class Gps
{
public:
  /// Create a GPS with no fix.
  ///
  /// @param[in] config the GPS's configuration section.
  /// @param[in] stream the receiver's bytes; must outlive this object.
  Gps(const GpsConfig_t& config, ByteStream& stream);

  /// Read what has arrived, at most `MAX_GPS_BYTES_PER_STEP`, and update the fix and its age.
  /// Does not block.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void step(uint64_t nowUs);

  /// Get the fix as of the last step.
  ///
  /// @return the fix, or `std::nullopt` if there was none within the stale timeout.
  [[nodiscard]] const std::optional<GpsFix_t>& fix() const { return m_fix; }

private:
  /// Make a fix from the held readings, if they are of the same second and it is a new one.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void pairReadings(uint64_t nowUs);

  GpsConfig_t m_config;              ///< The GPS's configuration section.
  ByteStream& m_stream;              ///< The receiver's bytes.
  NmeaParser m_parser;               ///< Holds a sentence split across steps.
  std::optional<RmcReading_t> m_rmc; ///< Latest position and UTC.
  std::optional<GgaReading_t> m_gga; ///< Latest altitude.
  std::optional<GpsFix_t> m_fix;     ///< The fix, while not stale.
  std::optional<int64_t> m_lastUtc;  ///< UTC of the last fix, stale or not, in Unix ms.
  uint64_t m_receivedUs{};           ///< When the last fix was received, in telescope µs.
};

} // namespace core
