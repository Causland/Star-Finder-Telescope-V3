/// @file
/// Tests for the simulator's runtime commands.

#include "core/axis_id.hpp"
#include "sim/clock.hpp"
#include "sim/gps_stream.hpp"
#include "sim/mount.hpp"
#include "sim/sim_command.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <expected>
#include <optional>
#include <string>
#include <string_view>
#include <variant>

namespace
{

using ::testing::HasSubstr;

TEST(SimCommand, ParsesFeedbackLost)
{
  const std::expected<sim::SimCommand, std::string> on{sim::parseSimCommand("feedback_lost el on")};
  const std::expected<sim::SimCommand, std::string> off{
      sim::parseSimCommand("  feedback_lost\tfocus off \r")};
  if (!on || !off)
  {
    FAIL() << "not parsed";
  }
  const auto* lost{std::get_if<sim::FeedbackLostCommand_t>(&*on)};
  const auto* restored{std::get_if<sim::FeedbackLostCommand_t>(&*off)};
  if (lost == nullptr || restored == nullptr)
  {
    FAIL() << "not feedback_lost";
  }
  EXPECT_EQ(lost->axis, core::AxisId::EL);
  EXPECT_TRUE(lost->lost);
  EXPECT_EQ(restored->axis, core::AxisId::FOCUS);
  EXPECT_FALSE(restored->lost);
}

TEST(SimCommand, ParsesSwitchStuck)
{
  const std::expected<sim::SimCommand, std::string> pressed{
      sim::parseSimCommand("switch_stuck el low pressed")};
  const std::expected<sim::SimCommand, std::string> released{
      sim::parseSimCommand("switch_stuck focus high released")};
  const std::expected<sim::SimCommand, std::string> off{
      sim::parseSimCommand("switch_stuck focus low off")};
  if (!pressed || !released || !off)
  {
    FAIL() << "not parsed";
  }
  const auto* first{std::get_if<sim::SwitchStuckCommand_t>(&*pressed)};
  const auto* second{std::get_if<sim::SwitchStuckCommand_t>(&*released)};
  const auto* third{std::get_if<sim::SwitchStuckCommand_t>(&*off)};
  if (first == nullptr || second == nullptr || third == nullptr)
  {
    FAIL() << "not switch_stuck";
  }
  EXPECT_EQ(first->axis, core::AxisId::EL);
  EXPECT_EQ(first->end, sim::LimitEnd::LOW);
  EXPECT_EQ(first->pressed, std::optional<bool>{true});
  EXPECT_EQ(second->axis, core::AxisId::FOCUS);
  EXPECT_EQ(second->end, sim::LimitEnd::HIGH);
  EXPECT_EQ(second->pressed, std::optional<bool>{false});
  EXPECT_EQ(third->pressed, std::nullopt);
}

TEST(SimCommand, ParsesGpsFix)
{
  const std::expected<sim::SimCommand, std::string> off{sim::parseSimCommand("gps_fix off")};
  if (!off)
  {
    FAIL() << off.error();
  }
  const auto* command{std::get_if<sim::GpsFixCommand_t>(&*off)};
  if (command == nullptr)
  {
    FAIL() << "not gps_fix";
  }
  EXPECT_FALSE(command->enabled);
}

TEST(SimCommand, RejectsBadCommandsWithTheReason)
{
  const auto error{[](std::string_view text) -> std::string
                   {
                     const std::expected<sim::SimCommand, std::string> command{
                         sim::parseSimCommand(text)};
                     return command ? std::string{"parsed"} : command.error();
                   }};

  EXPECT_THAT(error(""), HasSubstr("empty"));
  EXPECT_THAT(error("explode now"), HasSubstr("unknown command: explode"));
  EXPECT_THAT(error("feedback_lost el"), HasSubstr("usage: feedback_lost"));
  EXPECT_THAT(error("feedback_lost tilt on"), HasSubstr("not an axis: tilt"));
  EXPECT_THAT(error("feedback_lost el yes"), HasSubstr("not on or off: yes"));
  EXPECT_THAT(error("switch_stuck az low pressed"), HasSubstr("not el or focus: az"));
  EXPECT_THAT(error("switch_stuck el middle pressed"), HasSubstr("not low or high: middle"));
  EXPECT_THAT(error("switch_stuck el low stuck"), HasSubstr("not pressed, released, or off"));
  EXPECT_THAT(error("switch_stuck el low pressed now"), HasSubstr("usage: switch_stuck"));
  EXPECT_THAT(error("gps_fix maybe"), HasSubstr("not on or off: maybe"));
}

TEST(SimCommand, TextReadsBackAsTheSameCommand)
{
  for (const std::string_view text :
       {"feedback_lost az on", "feedback_lost focus off", "switch_stuck el high pressed",
        "switch_stuck focus low released", "switch_stuck el low off", "gps_fix on", "gps_fix off"})
  {
    const std::expected<sim::SimCommand, std::string> command{sim::parseSimCommand(text)};
    if (!command)
    {
      FAIL() << text << ": " << command.error();
    }
    EXPECT_EQ(sim::simCommandText(*command), text);
  }
}

TEST(SimCommand, AppliesToTheMountAndTheReceiver)
{
  const sim::Clock clock;
  sim::MountParams_t params{};
  params.axes.at(core::EL).startDeg = 45.0;
  params.axes.at(core::EL).low.switchDeg = 3.0;
  sim::Mount mount{params};
  sim::SimGpsStream gps{clock, sim::GpsParams_t{.timeToFixUs = 0}};

  sim::applySimCommand(sim::FeedbackLostCommand_t{.axis = core::AxisId::AZ, .lost = true}, 0, mount,
                       gps);
  sim::applySimCommand(sim::SwitchStuckCommand_t{.axis = core::AxisId::EL,
                                                 .end = sim::LimitEnd::LOW,
                                                 .pressed = true},
                       0, mount, gps);
  sim::applySimCommand(sim::GpsFixCommand_t{.enabled = false}, 0, mount, gps);

  const sim::MountTruth_t truth{mount.truth(0)};
  EXPECT_TRUE(truth.axes.at(core::AZ).feedbackLost);
  EXPECT_TRUE(truth.axes.at(core::EL).lowSwitch);
  EXPECT_EQ(truth.axes.at(core::EL).lowSwitchStuck, std::optional<bool>{true});
  EXPECT_FALSE(gps.hasFix());

  sim::applySimCommand(sim::GpsFixCommand_t{.enabled = true}, 0, mount, gps);
  EXPECT_TRUE(gps.hasFix());
}

TEST(SimCommand, ParsesTheSky)
{
  const std::expected<sim::SimCommand, std::string> two{
      sim::parseSimCommand("sky 180.5 30 0.5 200 -10 5.25 0 90")};
  const std::expected<sim::SimCommand, std::string> none{sim::parseSimCommand("sky")};
  if (!two || !none)
  {
    FAIL() << "not parsed";
  }
  const auto* sky{std::get_if<sim::SkyCommand_t>(&*two)};
  const auto* empty{std::get_if<sim::SkyCommand_t>(&*none)};
  if (sky == nullptr || empty == nullptr)
  {
    FAIL() << "not sky";
  }
  ASSERT_EQ(sky->targets.size(), 2U);
  EXPECT_EQ(sky->targets[0].azDeg, 180.5);
  EXPECT_EQ(sky->targets[0].elDeg, 30.0);
  EXPECT_EQ(sky->targets[0].diameterDeg, 0.5);
  EXPECT_EQ(sky->targets[0].level, 200.0);
  EXPECT_EQ(sky->targets[1].azDeg, -10.0);
  EXPECT_TRUE(empty->targets.empty());
  EXPECT_EQ(sim::simCommandText(*two), "sky 180.5 30 0.5 200 -10 5.25 0 90");
}

TEST(SimCommand, RefusesABadSky)
{
  for (const std::string_view line :
       {"sky 1", "sky 1 2 3", "sky 1 2 3 4 5", "sky 1 2 x 4", "sky 1 2 -3 4", "sky 1 2 3 -4"})
  {
    EXPECT_FALSE(sim::parseSimCommand(line).has_value()) << line;
  }
}

} // namespace
