/// @file
/// The command line a rebooting simulator re-executes itself with.

#include "sim/reboot_args.hpp"

#include <cstddef>
#include <string_view>

namespace sim
{

std::vector<std::string> rebootArgs(std::span<char* const> argv, uint16_t commandPort,
                                    uint16_t otaPort)
{
  std::vector<std::string> args{argv.begin(), argv.end()};
  bool commandFound{false};
  bool otaFound{false};
  for (std::size_t i{1}; i + 1 < args.size(); i += 2)
  {
    const std::string_view name{args.at(i)};
    if (name == "--port")
    {
      args.at(i + 1) = std::to_string(commandPort);
      commandFound = true;
    }
    else if (name == "--ota-port")
    {
      args.at(i + 1) = std::to_string(otaPort);
      otaFound = true;
    }
  }
  if (!commandFound)
  {
    args.emplace_back("--port");
    args.push_back(std::to_string(commandPort));
  }
  if (!otaFound)
  {
    args.emplace_back("--ota-port");
    args.push_back(std::to_string(otaPort));
  }
  return args;
}

} // namespace sim
