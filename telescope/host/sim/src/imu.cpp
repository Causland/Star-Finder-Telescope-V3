/// @file
/// The simulated IMU.

#include "sim/imu.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

namespace sim
{

namespace
{

/// @param[in] deg an angle, in degrees.
/// @return the angle, in radians.
double toRad(double deg)
{
  return deg * std::numbers::pi / 180.0;
}

/// @param[in] a a vector.
/// @param[in] b a vector.
/// @return their dot product.
double dot(const core::Vec3_t& a, const core::Vec3_t& b)
{
  return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

/// @param[in] a a vector.
/// @param[in] b a vector.
/// @return their sum.
core::Vec3_t operator+(const core::Vec3_t& a, const core::Vec3_t& b)
{
  return {.x = a.x + b.x, .y = a.y + b.y, .z = a.z + b.z};
}

/// @param[in] k a factor.
/// @param[in] v a vector.
/// @return the vector scaled by the factor.
core::Vec3_t operator*(double k, const core::Vec3_t& v)
{
  return {.x = k * v.x, .y = k * v.y, .z = k * v.z};
}

/// Three axes of one frame, in another.
struct Axes_t
{
  core::Vec3_t x; ///< First axis.
  core::Vec3_t y; ///< Second axis.
  core::Vec3_t z; ///< Third axis.
};

/// @param[in] frame a frame's axes, in a parent frame.
/// @param[in] v a vector in that frame.
/// @return the vector in the parent frame.
core::Vec3_t toParent(const Axes_t& frame, const core::Vec3_t& v)
{
  return (v.x * frame.x) + (v.y * frame.y) + (v.z * frame.z);
}

/// @param[in] frame a frame's axes, in a parent frame.
/// @param[in] v a vector in the parent frame.
/// @return the vector in the frame.
core::Vec3_t fromParent(const Axes_t& frame, const core::Vec3_t& v)
{
  return {.x = dot(frame.x, v), .y = dot(frame.y, v), .z = dot(frame.z, v)};
}

/// @param[in] params the base's heading and tilt.
/// @return the base's forward, left, and up axes in the world frame (east, north, up).
Axes_t baseInWorld(const ImuParams_t& params)
{
  const double heading{toRad(params.baseHeadingDeg)};
  const double pitch{toRad(params.basePitchDeg)};
  const double roll{toRad(params.baseRollDeg)};

  // Level, turned to the heading.
  const core::Vec3_t forward0{.x = std::sin(heading), .y = std::cos(heading), .z = 0.0};
  const core::Vec3_t left0{.x = -std::cos(heading), .y = std::sin(heading), .z = 0.0};
  const core::Vec3_t up0{.x = 0.0, .y = 0.0, .z = 1.0};

  // Pitch about left: forward rises toward up.
  const core::Vec3_t forward1{(std::cos(pitch) * forward0) + (std::sin(pitch) * up0)};
  const core::Vec3_t up1{(-std::sin(pitch) * forward0) + (std::cos(pitch) * up0)};

  // Roll about forward: left rises toward up.
  const core::Vec3_t left2{(std::cos(roll) * left0) + (std::sin(roll) * up1)};
  const core::Vec3_t up2{(-std::sin(roll) * left0) + (std::cos(roll) * up1)};
  return {.x = forward1, .y = left2, .z = up2};
}

/// @param[in] azDeg the azimuth axis angle, clockwise from above, in degrees.
/// @param[in] elDeg the elevation axis angle, up positive, in degrees.
/// @return the tube's axes in the base frame (forward, left, up).
Axes_t tubeInBase(double azDeg, double elDeg)
{
  const double az{toRad(azDeg)};
  const double el{toRad(elDeg)};
  // Clockwise from above turns forward toward the right, which is -left.
  const core::Vec3_t level{.x = std::cos(az), .y = -std::sin(az), .z = 0.0};
  const core::Vec3_t axle{.x = std::sin(az), .y = std::cos(az), .z = 0.0};
  const core::Vec3_t up{.x = 0.0, .y = 0.0, .z = 1.0};
  return {.x = (std::cos(el) * level) + (std::sin(el) * up),
          .y = axle,
          .z = (-std::sin(el) * level) + (std::cos(el) * up)};
}

/// @param[in] params the base's heading and tilt.
/// @param[in] azDeg the azimuth axis angle, in degrees.
/// @param[in] elDeg the elevation axis angle, in degrees.
/// @return the tube's axes in the world frame.
Axes_t tubeInWorld(const ImuParams_t& params, double azDeg, double elDeg)
{
  const Axes_t base{baseInWorld(params)};
  const Axes_t tube{tubeInBase(azDeg, elDeg)};
  return {.x = toParent(base, tube.x), .y = toParent(base, tube.y), .z = toParent(base, tube.z)};
}

/// World up, in the world frame.
constexpr core::Vec3_t WORLD_UP{.x = 0.0, .y = 0.0, .z = 1.0};

} // namespace

ImuModel::ImuModel(const ImuParams_t& params) : m_params{params}, m_rng{params.seed} {}

/// @details
/// The field points to magnetic north, `declinationDeg` east of true north, and dips
/// `inclinationDeg` below the horizontal.
TubeVectors_t ImuModel::truth(double azDeg, double elDeg) const
{
  const Axes_t tube{tubeInWorld(m_params, azDeg, elDeg)};
  const double declination{toRad(m_params.field.declinationDeg)};
  const double inclination{toRad(m_params.field.inclinationDeg)};
  const double horizontalUT{m_params.field.totalUT * std::cos(inclination)};
  const core::Vec3_t fieldUT{.x = horizontalUT * std::sin(declination),
                             .y = horizontalUT * std::cos(declination),
                             .z = -m_params.field.totalUT * std::sin(inclination)};
  return {.accelG = fromParent(tube, WORLD_UP), .magUT = fromParent(tube, fieldUT)};
}

double ImuModel::tubeElevationDeg(double azDeg, double elDeg) const
{
  const double sine{std::clamp(dot(tubeInWorld(m_params, azDeg, elDeg).x, WORLD_UP), -1.0, 1.0)};
  return std::asin(sine) * 180.0 / std::numbers::pi;
}

double ImuModel::tubeAzimuthDeg(double azDeg, double elDeg) const
{
  const core::Vec3_t sky{tubeInWorld(m_params, azDeg, elDeg).x};
  // World x is east and y north, so atan2(east, north) is the heading clockwise from north.
  const double headingDeg{std::atan2(sky.x, sky.y) * 180.0 / std::numbers::pi};
  return headingDeg < 0.0 ? headingDeg + 360.0 : headingDeg;
}

// NOLINTBEGIN(bugprone-easily-swappable-parameters): axis angles, then sky angles; named.
std::optional<TubeOffset_t> ImuModel::seenAlongTube(double azDeg, double elDeg, double skyAzDeg,
                                                    double skyElDeg) const
// NOLINTEND(bugprone-easily-swappable-parameters)
{
  const double az{toRad(skyAzDeg)};
  const double el{toRad(skyElDeg)};
  const core::Vec3_t world{
      .x = std::cos(el) * std::sin(az), .y = std::cos(el) * std::cos(az), .z = std::sin(el)};
  const core::Vec3_t seen{fromParent(tubeInWorld(m_params, azDeg, elDeg), world)};
  if (seen.x <= 0.0)
  {
    return std::nullopt;
  }
  constexpr double DEG{180.0 / std::numbers::pi};
  // The tube's y axis points left.
  return TubeOffset_t{.rightDeg = -seen.y / seen.x * DEG, .upDeg = seen.z / seen.x * DEG};
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): a time, then two angles; named.
core::ImuSample_t ImuModel::sample(uint64_t atUs, double azDeg, double elDeg)
{
  const TubeVectors_t truthNow{truth(azDeg, elDeg)};
  const auto noise{[this](double sigma) -> core::Vec3_t
                   {
                     const double x{sigma * m_normal(m_rng)};
                     const double y{sigma * m_normal(m_rng)};
                     const double z{sigma * m_normal(m_rng)};
                     return {.x = x, .y = y, .z = z};
                   }};
  const core::Vec3_t accelG{truthNow.accelG + m_params.accelBiasG + noise(m_params.accelNoiseG)};
  const core::Vec3_t magUT{truthNow.magUT + m_params.magBiasUT + noise(m_params.magNoiseUT)};
  return {.accelG = accelG, .magUT = magUT, .atUs = atUs};
}

SimImu::SimImu(Mount& mount, const Clock& clock, const ImuParams_t& params)
    : m_mount{mount}, m_clock{clock}, m_model{params},
      m_periodUs{std::max<uint64_t>(params.samplePeriodUs, 1)}
{
}

std::optional<core::ImuSample_t> SimImu::read()
{
  return readAt(m_clock.nowUs());
}

/// @details
/// The sample's pose is the mount's truth at the sample time. The mount takes a time earlier
/// than its last as its last, so a sample first read late shows the pose up to one period
/// later than its time; that is within the sensors' own low-pass.
std::optional<core::ImuSample_t> SimImu::readAt(uint64_t nowUs)
{
  const std::scoped_lock lock{m_mutex};
  const uint64_t sampleUs{nowUs / m_periodUs * m_periodUs};
  if (m_latest && sampleUs <= m_latest->atUs)
  {
    return m_latest;
  }
  const MountTruth_t truth{m_mount.truth(sampleUs)};
  m_latest =
      m_model.sample(sampleUs, truth.axes.at(core::AZ).axisDeg, truth.axes.at(core::EL).axisDeg);
  return m_latest;
}

} // namespace sim
