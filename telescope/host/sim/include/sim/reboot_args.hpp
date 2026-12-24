/// @file
/// The command line a rebooting simulator re-executes itself with.

#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace sim
{

/// Build the arguments for a simulated reboot, so the new process listens where this one did.
///
/// @details
/// Arguments after the program name are read in `--name value` pairs, as `telescope-sim` parses
/// them. The value of `--port` becomes `commandPort`, the value of `--ota-port` becomes `otaPort`
/// and the value of `--capture-port` becomes `capturePort`; an option that is absent is appended
/// with its port. Everything else, `--live-view-port` included, is kept unchanged and in order.
///
/// @param[in] argv the program's arguments, the program name first.
/// @param[in] commandPort the bound command port.
/// @param[in] otaPort the bound OTA port.
/// @param[in] capturePort the bound capture port.
/// @return the new arguments, the program name first.
[[nodiscard]] std::vector<std::string> rebootArgs(std::span<char* const> argv, uint16_t commandPort,
                                                  uint16_t otaPort, uint16_t capturePort);

} // namespace sim
