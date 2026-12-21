/// @file
/// The simulator's truth channel: the mount's ground truth as JSON datagrams on localhost.

#pragma once

#include "runtime/udp_sender.hpp"
#include "sim/clock.hpp"
#include "sim/gps_stream.hpp"
#include "sim/imu.hpp"
#include "sim/mount.hpp"

#include <atomic>
#include <cstdint>
#include <expected>
#include <string>
#include <thread>

namespace sim
{

/// The simulation's ground truth at one time.
struct SimTruth_t
{
  MountTruth_t mount; ///< The mount, with its time.
  double tubeAzDeg{}; ///< True azimuth of the tube's sky end, clockwise from north, in degrees.
  double tubeElDeg{}; ///< True elevation of the tube above the horizon, in degrees.
  bool gpsFix{};      ///< The GPS receiver has a fix: its sentences from now on report one.
};

/// The simulation's ground truth as one line of JSON (no trailing newline): the telescope time,
/// the true sky pointing, the GPS fix, and per axis (`az`, `el`, `focus`) the `AxisTruth_t`
/// fields. For example:
///
///     {"t_us":1500000,"tube_az_deg":32.5,"tube_el_deg":45,"gps_fix":false,
///     "az":{"axis_deg":12.5,"shaft_deg":12.5,"shaft_speed_dps":0,"pulse_us":null,...},
///     "el":{...},"focus":{...}}
///
/// `pulse_us` is `null` while the servo is unpowered; a non-finite number is written as `null`.
///
/// @param[in] truth the truth to write.
///
/// @return the JSON text.
[[nodiscard]] std::string truthJson(const SimTruth_t& truth);

/// Sends the simulation's ground truth (`truthJson`) to a UDP port on 127.0.0.1 at a fixed rate,
/// from its own thread, so tests can compare what the telescope believes with what is true.
///
/// Sim-only: nothing in the firmware reads it. Datagrams are best effort, as telemetry is.
class TruthPublisher
{
public:
  /// Default send rate, in Hz.
  static constexpr double DEFAULT_RATE_HZ{50.0};

  /// Describe the publisher; nothing is sent until `start`.
  ///
  /// @param[in] clock the telescope clock.
  /// @param[in] mount the mount whose truth is sent.
  /// @param[in] imu the IMU's parameters: the base orientation, for the true sky pointing.
  /// @param[in] gps the GPS receiver whose fix is sent.
  /// @param[in] port the UDP port on 127.0.0.1 to send to; must not be 0.
  /// @param[in] rateHz datagrams per second; must be greater than 0.
  ///
  /// The clock, mount, and receiver must outlive the publisher.
  TruthPublisher(const Clock& clock, Mount& mount, const ImuParams_t& imu, SimGpsStream& gps,
                 uint16_t port, double rateHz = DEFAULT_RATE_HZ);
  TruthPublisher(const TruthPublisher&) = delete;
  TruthPublisher& operator=(const TruthPublisher&) = delete;
  TruthPublisher(TruthPublisher&&) = delete;
  TruthPublisher& operator=(TruthPublisher&&) = delete;
  /// Stops the thread if it still runs.
  ~TruthPublisher();

  /// Open the UDP socket and start the thread. Call once.
  ///
  /// @return nothing, or the `errno` of the failing socket call; the thread does not start then.
  [[nodiscard]] std::expected<void, int> start();

  /// Ask the thread to finish its current pass, and wait for it.
  void stop();

private:
  /// The thread's loop; returns once `m_stopping` is set.
  void run();

  const Clock& m_clock;         ///< Telescope time.
  Mount& m_mount;               ///< Source of the mount's truth.
  ImuModel m_imu;               ///< The base orientation; publisher thread only after `start`.
  SimGpsStream& m_gps;          ///< Source of the GPS fix.
  uint16_t m_port;              ///< Destination port on 127.0.0.1.
  uint64_t m_periodUs;          ///< Time between datagrams, in µs.
  runtime::UdpSender m_sender;  ///< UDP socket; publisher thread only after `start`.
  std::atomic<bool> m_stopping; ///< Set by `stop`; the thread returns when it sees it.
  std::thread m_thread;         ///< Runs `run`.
};

} // namespace sim
