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
/// them. The value of `--port` becomes `commandPort` and the value of `--ota-port` becomes
/// `otaPort`; an option that is absent is appended with its port. Everything else is kept
/// unchanged and in order.
///
/// @param[in] argv the program's arguments, the program name first.
/// @param[in] commandPort the bound command port.
/// @param[in] otaPort the bound OTA port.
/// @return the new arguments, the program name first.
[[nodiscard]] std::vector<std::string> rebootArgs(std::span<char* const> argv, uint16_t commandPort,
                                                  uint16_t otaPort);

} // namespace sim
