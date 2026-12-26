/// @file
/// Tests for sim::rebootArgs.

#include "sim/reboot_args.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <iterator>
#include <string>
#include <vector>

namespace
{

/// @param[in,out] args the arguments; must outlive the result.
/// @return pointers to the arguments' characters, as `main` gets them.
std::vector<char*> argvOf(std::vector<std::string>& args)
{
  std::vector<char*> argv;
  argv.reserve(args.size());
  // cppcheck-suppress constParameterReference ; false positive: `data` must give a mutable pointer.
  const auto characters = [](std::string& arg)
  {
    return arg.data();
  };
  std::ranges::transform(args, std::back_inserter(argv), characters);
  return argv;
}

TEST(RebootArgs, ReplacesPorts)
{
  std::vector<std::string> args{"sim", "--port",         "0", "--settings",       "s", "--ota-port",
                                "0",   "--capture-port", "0", "--live-view-port", "0"};
  const std::vector<std::string> expected{"sim",   "--port",           "8000",  "--settings",
                                          "s",     "--ota-port",       "41234", "--capture-port",
                                          "41235", "--live-view-port", "0"};

  EXPECT_EQ(sim::rebootArgs(argvOf(args), 8000, 41234, 41235), expected);
}

TEST(RebootArgs, AppendsMissingOtaAndCapturePorts)
{
  std::vector<std::string> args{"sim", "--port", "0"};
  const std::vector<std::string> expected{"sim",  "--port",         "8000", "--ota-port",
                                          "8004", "--capture-port", "8006"};

  EXPECT_EQ(sim::rebootArgs(argvOf(args), 8000, 8004, 8006), expected);
}

TEST(RebootArgs, AppendsEveryPortWhenAbsent)
{
  std::vector<std::string> args{"sim", "--settings", "s"};
  const std::vector<std::string> expected{
      "sim", "--settings", "s", "--port", "8000", "--ota-port", "8004", "--capture-port", "8006"};

  EXPECT_EQ(sim::rebootArgs(argvOf(args), 8000, 8004, 8006), expected);
}

TEST(RebootArgs, LeavesAPortLikeValueOfAnotherOptionAlone)
{
  // The first "--port" is the value of --settings, not an option.
  std::vector<std::string> args{"sim", "--settings", "--port", "--port", "1"};
  const std::vector<std::string> expected{"sim",    "--settings",     "--port",
                                          "--port", "8000",           "--ota-port",
                                          "8004",   "--capture-port", "8006"};

  EXPECT_EQ(sim::rebootArgs(argvOf(args), 8000, 8004, 8006), expected);
}

} // namespace
