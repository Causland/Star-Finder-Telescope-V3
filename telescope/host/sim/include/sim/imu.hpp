/// @file
/// The simulated IMU: accelerometer and magnetometer readings from the true tube orientation.
///
/// Frames, all right-handed:
///
/// - **World**: east, north, up (ENU), at the telescope's location.
/// - **Base**: fixed to the mount's base. Forward is the direction the tube points at azimuth
///   axis angle 0 and elevation axis angle 0; up is the azimuth axis; left completes the frame.
///   On a level base, forward points `baseHeadingDeg` clockwise from true north.
/// - **Tube**: the firmware's tube frame (`core::ImuSample_t`): x along the tube toward its sky
///   end, y along the elevation axis, z = x × y. At elevation 0, y points to the tube's left and
///   z up (forward, left, up).
///
/// Axis angles, as the mount's truth gives them:
///
/// - **Azimuth** positive turns the tube clockwise seen from above (north toward east), as
///   compass azimuth runs. (The architecture docs leave this sign open; this is the sim's
///   choice.)
/// - **Elevation** positive raises the tube's sky end (docs: positive elevation is up). On a
///   level base, the elevation axis angle is the tube's elevation above the horizon.
///
/// Base tilt is applied as pitch, then roll, about the base's own axes: `basePitchDeg` positive
/// raises the forward side, `baseRollDeg` positive raises the left side.
///
/// The accelerometer reads gravity's reaction, +1 g toward world up; the magnetometer the
/// Earth's field. Both are then expressed in the tube frame, plus the sensor's bias and
/// Gaussian noise. With a level base and no bias or noise, the accelerometer reads exactly
/// (sin e, 0, cos e) at elevation e, whatever the azimuth, and `core::Imu`'s elevation
/// (`atan2(x, hypot(y, z))`) is the true tube elevation. The magnetometer turns about the tube's
/// z axis with azimuth; heading is recovered on the ground from the elevation axle (tube y)
/// and gravity (see 05-pointing-and-time.md).

#pragma once

#include "core/hw/imu_sensor.hpp"
#include "core/vec3.hpp"
#include "sim/clock.hpp"
#include "sim/mount.hpp"

#include <cstdint>
#include <mutex>
#include <optional>
#include <random>

namespace sim
{

/// The Earth's magnetic field at the telescope.
struct MagneticField_t
{
  double totalUT{50.0};      ///< Total intensity, in µT.
  double inclinationDeg{65}; ///< Dip below the horizontal, in degrees; positive points down.
  double declinationDeg{};   ///< Magnetic north from true north, east positive, in degrees.
};

/// The simulated IMU and how the mount's base stands.
struct ImuParams_t
{
  double baseHeadingDeg{}; ///< Heading of the base's forward direction (azimuth axis angle 0),
                           ///< clockwise from true north, in degrees.
  double basePitchDeg{};   ///< Base tilt raising its forward side, in degrees.
  double baseRollDeg{};    ///< Base tilt raising its left side, in degrees.
  MagneticField_t field;   ///< The Earth's field.
  core::Vec3_t accelBiasG; ///< Accelerometer bias, in the tube frame, in g.
  double accelNoiseG{};    ///< Accelerometer noise standard deviation per component, in g.
  core::Vec3_t magBiasUT;  ///< Magnetometer hard-iron bias, in the tube frame, in µT.
  double magNoiseUT{};     ///< Magnetometer noise standard deviation per component, in µT.
  uint64_t samplePeriodUs{20'000}; ///< Sample period, in µs: 50 Hz, as the real reader.
  uint64_t seed{1};                ///< Noise generator seed; equal seeds give equal noise.
};

/// Noise-free sensor vectors in the tube frame.
struct TubeVectors_t
{
  core::Vec3_t accelG; ///< Gravity's reaction, in g: 1 g toward world up.
  core::Vec3_t magUT;  ///< The Earth's field, in µT.
};

/// Where a point of the sky is as seen along the tube, as tangents given in degrees: near the
/// middle of the picture, plain degrees.
struct TubeOffset_t
{
  double rightDeg{}; ///< Toward the tube's right.
  double upDeg{};    ///< Toward the tube's up side.
};

/// The IMU's physics: the true pose to sensor readings, with bias and noise. Not thread-safe.
class ImuModel
{
public:
  /// @param[in] params the IMU and the base.
  explicit ImuModel(const ImuParams_t& params);

  /// @param[in] azDeg the true azimuth axis angle, in degrees.
  /// @param[in] elDeg the true elevation axis angle, in degrees.
  /// @return the noise-free, bias-free vectors in the tube frame at that pose.
  [[nodiscard]] TubeVectors_t truth(double azDeg, double elDeg) const;

  /// @param[in] azDeg the true azimuth axis angle, in degrees.
  /// @param[in] elDeg the true elevation axis angle, in degrees.
  /// @return the tube's true elevation above the horizon at that pose, in degrees.
  [[nodiscard]] double tubeElevationDeg(double azDeg, double elDeg) const;

  /// @param[in] azDeg the true azimuth axis angle, in degrees.
  /// @param[in] elDeg the true elevation axis angle, in degrees.
  /// @return the tube's true azimuth at that pose: the heading of its sky end, clockwise from
  ///         true north, in [0, 360) degrees. Undefined (any value) with the tube at the zenith.
  [[nodiscard]] double tubeAzimuthDeg(double azDeg, double elDeg) const;

  /// @param[in] azDeg the true azimuth axis angle, in degrees.
  /// @param[in] elDeg the true elevation axis angle, in degrees.
  /// @param[in] skyAzDeg an azimuth, clockwise from true north, in degrees.
  /// @param[in] skyElDeg an elevation above the horizon, in degrees.
  /// @return where that point of the sky is as seen along the tube at that pose, or none if it is
  ///         90° away or more.
  [[nodiscard]] std::optional<TubeOffset_t> seenAlongTube(double azDeg, double elDeg,
                                                          double skyAzDeg, double skyElDeg) const;

  /// Take one reading: the truth plus bias and the next noise draws.
  ///
  /// @param[in] atUs the reading's telescope time, in µs.
  /// @param[in] azDeg the true azimuth axis angle, in degrees.
  /// @param[in] elDeg the true elevation axis angle, in degrees.
  ///
  /// @return the sample, with a magnetometer reading.
  [[nodiscard]] core::ImuSample_t sample(uint64_t atUs, double azDeg, double elDeg);

private:
  ImuParams_t m_params;                ///< The IMU and the base.
  std::mt19937_64 m_rng;               ///< Noise source, seeded from the params.
  std::normal_distribution<> m_normal; ///< Standard normal draws.
};

/// The tube's accelerometer and magnetometer on the simulated mount.
///
/// Like the real reader, samples on its own schedule, at every whole multiple of the sample
/// period, and returns the same sample until the next one. A sample is computed lazily, when
/// first read, from the mount's truth at its time. Thread-safe.
class SimImu final : public core::ImuSensor
{
public:
  /// @param[in] mount the mount; must outlive the IMU.
  /// @param[in] clock the telescope clock; must outlive the IMU.
  /// @param[in] params the IMU and the base.
  SimImu(Mount& mount, const Clock& clock, const ImuParams_t& params);

  /// @copydoc core::ImuSensor::read
  [[nodiscard]] std::optional<core::ImuSample_t> read() override;

  /// `read` at a given time, for tests.
  ///
  /// @param[in] nowUs the telescope time, in µs; earlier than a previous call's is taken as
  ///            that.
  ///
  /// @return the latest sample at or before that time.
  [[nodiscard]] std::optional<core::ImuSample_t> readAt(uint64_t nowUs);

private:
  Mount& m_mount;                            ///< The mount.
  const Clock& m_clock;                      ///< Telescope time.
  std::mutex m_mutex;                        ///< Guards everything below.
  ImuModel m_model;                          ///< The sensors' physics.
  uint64_t m_periodUs;                       ///< Sample period, in µs; at least 1.
  std::optional<core::ImuSample_t> m_latest; ///< The latest sample, or none yet.
};

} // namespace sim
