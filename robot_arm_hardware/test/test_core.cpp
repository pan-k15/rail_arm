// Conversion, brake order, homing, soft limits and the comms watchdog on the mock bus.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "robot_arm_hardware/mock_bus.hpp"
#include "robot_arm_hardware/rail_arm_core.hpp"
#include "robot_arm_hardware/template_bus.hpp"

using namespace robot_arm_hardware;  // NOLINT

namespace
{
constexpr double kDt = 0.005;

AxisConfig rail(double direction = 1.0)
{
  AxisConfig a;
  a.name = "rail_joint";
  a.is_rail = true;
  a.gear_ratio = 10.0;
  a.travel_per_pinion_turn = 0.4 / 3.0;
  a.direction = direction;
  a.lower = 0.005;
  a.upper = 2.495;
  a.max_velocity = 1.0;
  return a;
}

AxisConfig joint(const std::string & name, bool brake)
{
  AxisConfig a;
  a.name = name;
  a.gear_ratio = 50.0;
  a.lower = -2.0;
  a.upper = 2.0;
  a.max_velocity = 1.0;
  a.has_brake = brake;
  return a;
}

// Axis 0 = rail, 1 = joint with a brake, 2 = joint without
struct Rig
{
  explicit Rig(double rail_start = 0.3, double direction = 1.0, bool rail_brake = false)
  {
    std::vector<AxisConfig> axes{rail(direction), joint("joint2", true), joint("joint4", false)};
    axes[0].has_brake = rail_brake;
    auto b = std::make_unique<MockBus>(
      std::vector<double>{0.0, axes[1].to_turns(0.4), 0.0},
      MockBus::Rail{0, direction * axes[0].turns_per_unit(), rail_start});
    b->set_has_brake(0, rail_brake);
    b->set_has_brake(2, false);
    bus = b.get();
    core = std::make_unique<RailArmCore>(
      axes, HomingConfig{}, SafetyConfig{}, std::move(b),
      [](const std::vector<double> &, std::vector<double> & e) {e = {0.0, 40.0, 0.0};});
    std::string error;
    EXPECT_TRUE(core->open(error)) << error;
  }
  void activate()
  {
    std::string error;
    ASSERT_TRUE(core->activate(error)) << error;
    for (std::size_t i = 0; i < 3; ++i) {
      core->set_command(i, core->position(i), 0.0);
    }
  }
  bool cycle(int n = 1)
  {
    for (int i = 0; i < n; ++i) {
      std::string error;
      if (!core->read(kDt, error)) {
        return false;
      }
      core->write(kDt);
      max_step = std::max(max_step, std::abs(bus->rail_position() - last_rail) / kDt);
      last_rail = bus->rail_position();
    }
    return true;
  }
  // Seconds until homing ends
  double home()
  {
    std::string message;
    EXPECT_TRUE(core->start_homing(1.5, 1.0, message)) << message;
    last_rail = bus->rail_position();
    max_step = 0.0;
    int n = 0;
    while (core->homing().running() && n < 40000) {
      cycle();
      ++n;
    }
    cycle(2);
    return n * kDt;
  }
  long index(const std::string & event) const
  {
    const auto it = std::find(bus->events.begin(), bus->events.end(), event);
    return it == bus->events.end() ? -1 : it - bus->events.begin();
  }
  MockBus * bus;
  std::unique_ptr<RailArmCore> core;
  double max_step = 0.0, last_rail = 0.0;
};
}  // namespace

TEST(Conversion, RailBothWays)
{
  const AxisConfig a = rail();
  EXPECT_NEAR(a.to_turns(0.4 / 3.0), 10.0, 1e-9);          // one pinion turn = 10 motor turns
  EXPECT_NEAR(a.from_turns(1.0), 0.0133333, 1e-6);
  EXPECT_NEAR(a.rate_to_turns(1.0) * 60.0, 4500.0, 1e-6);  // rpm at 1 m/s, as in the CAD report
  // CAD report: 0.215 Nm at the motor for 91 N with losses; without losses 0.193 Nm
  EXPECT_NEAR(a.effort_to_motor(91.0), 0.1931, 1e-4);
  for (double direction : {1.0, -1.0}) {
    AxisConfig b = rail(direction);
    b.zero_offset = 0.123;
    for (double x : {0.0, 0.7, 2.5}) {
      EXPECT_NEAR(b.from_turns(b.to_turns(x)), x, 1e-12);
      EXPECT_NEAR(b.rate_from_turns(b.rate_to_turns(x)), x, 1e-12);
      EXPECT_NEAR(b.effort_from_motor(b.effort_to_motor(x)), x, 1e-12);
    }
  }
}

TEST(Conversion, CalibratedPinionScalesTheTravel)
{
  AxisConfig a = rail();
  const double turns = a.to_turns(2.0);
  a.travel_per_pinion_turn = 0.12566;
  EXPECT_NEAR(a.from_turns(turns), 2.0 * 0.12566 / (0.4 / 3.0), 1e-9);
}

TEST(Conversion, JointBothWays)
{
  AxisConfig a = joint("j", false);
  a.direction = -1.0;
  a.zero_offset = 0.2;
  EXPECT_NEAR(a.to_turns(0.2 + 2.0 * M_PI), -50.0, 1e-9);
  EXPECT_NEAR(a.from_turns(a.to_turns(-1.3)), -1.3, 1e-12);
  EXPECT_NEAR(a.effort_to_motor(50.0), -1.0, 1e-12);
}

TEST(Brakes, ReleaseOnlyAfterHoldTorque)
{
  Rig r;
  r.activate();
  EXPECT_TRUE(r.bus->axis(1).brake_on);
  EXPECT_NEAR(r.bus->axis(1).command.torque_ff, 40.0 / 50.0, 1e-9);   // motor side
  r.cycle(100);
  EXPECT_TRUE(r.core->ready());
  EXPECT_FALSE(r.bus->axis(1).brake_on);
  EXPECT_LT(r.index("hold 1"), r.index("enable 1"));
  EXPECT_LT(r.index("enable 1"), r.index("brake_off 1"));
  EXPECT_EQ(r.index("brake_off 2"), -1);                              // no brake output on this axis
  EXPECT_EQ(r.bus->releases_without_hold, 0);
}

TEST(Brakes, NoMotionUntilReleased)
{
  Rig r;
  r.activate();
  r.core->set_command(1, 0.41, 0.0);
  for (int i = 0; i < 100 && !r.core->ready(); ++i) {
    EXPECT_NEAR(r.bus->axis(1).command.position, r.core->axes()[1].to_turns(0.4), 1e-9);
    r.cycle();
  }
  r.cycle(50);
  EXPECT_NEAR(r.core->position(1), 0.41, 1e-9);
  EXPECT_EQ(r.bus->moves_with_brake_on, 0);
}

TEST(Brakes, EngageBeforeTorqueOff)
{
  Rig r;
  r.activate();
  r.cycle(100);
  r.core->set_command(1, 0.41, 0.5);
  r.cycle(1);                                                          // stop in the middle of a move
  r.bus->events.clear();
  r.core->engage_brakes();
  r.core->hold();
  EXPECT_TRUE(r.bus->axis(1).brake_on);
  EXPECT_TRUE(r.bus->axis(1).enabled);                                 // still carrying the load
  r.core->release_braked_axes();
  EXPECT_LT(r.index("brake_on 1"), r.index("disable 1"));
  EXPECT_FALSE(r.bus->axis(1).enabled);
  EXPECT_TRUE(r.bus->axis(0).enabled);                                 // rail without a brake: servo hold
  EXPECT_TRUE(r.bus->axis(2).enabled);
  EXPECT_EQ(r.bus->moves_with_brake_on, 0);
}

TEST(Brakes, RailBrakeIsUsedWhenThereIsOne)
{
  Rig r(0.3, 1.0, true);
  r.activate();
  r.cycle(100);
  EXPECT_LT(r.index("enable 0"), r.index("brake_off 0"));
  r.core->engage_brakes();
  EXPECT_TRUE(r.bus->axis(0).brake_on);
}

TEST(Comms, BrakesAfterFiftyMilliseconds)
{
  Rig r;
  r.activate();
  r.cycle(100);
  r.bus->silent = true;
  EXPECT_TRUE(r.cycle(9));                                             // 45 ms
  EXPECT_FALSE(r.bus->axis(1).brake_on);
  EXPECT_FALSE(r.cycle(3));
  EXPECT_TRUE(r.bus->axis(1).brake_on);
  EXPECT_FALSE(r.core->active());
}

TEST(Homing, Normal)
{
  for (double direction : {1.0, -1.0}) {
    Rig r(0.3, direction);
    r.activate();
    r.cycle(100);
    const double t = r.home();
    ASSERT_TRUE(r.core->homed()) << r.core->homing().message();
    EXPECT_NEAR(r.core->position(0), 0.01, 1e-6);
    EXPECT_NEAR(r.bus->rail_position(), 0.01, 2e-4);                   // the true position agrees
    EXPECT_LE(r.max_step, 0.05 + 1e-6);
    EXPECT_NEAR(t, 0.3 / 0.05 + 0.02 / 0.05 + 0.02 / 0.01 + 0.01 / 0.01, 0.5);
  }
}

TEST(Homing, StartsOnTheSwitch)
{
  Rig r(-0.004);
  r.activate();
  r.cycle(100);
  r.home();
  ASSERT_TRUE(r.core->homed()) << r.core->homing().message();
  EXPECT_NEAR(r.bus->rail_position(), 0.01, 2e-4);
}

TEST(Homing, SwitchNeverCloses)
{
  Rig r;
  r.bus->switch_mode = MockBus::Switch::NEVER_CLOSES;
  r.activate();
  r.cycle(100);
  const double t = r.home();
  EXPECT_EQ(r.core->homing().state(), HomingState::FAILED);
  EXPECT_NEAR(t, 2.6 / 0.05, 1.0);
  const double stopped = r.bus->rail_position();
  r.core->set_command(0, 1.0, 0.0);
  r.cycle(50);
  EXPECT_NEAR(r.bus->rail_position(), stopped, 1e-9);                  // holds, and stays locked
}

TEST(Homing, SwitchStuckClosed)
{
  Rig r;
  r.bus->switch_mode = MockBus::Switch::STUCK_CLOSED;
  r.activate();
  r.cycle(100);
  r.home();
  EXPECT_EQ(r.core->homing().state(), HomingState::FAILED);
  EXPECT_LT(r.bus->rail_position(), 0.3 + 0.11);
}

TEST(Homing, TimesOut)
{
  HomingConfig c;
  c.timeout = 1.0;
  RailHoming h(c);
  h.start(1.0);
  double x = 1.0;
  int n = 0;
  for (; h.running() && n < 1000; ++n) {
    x = h.update(x, false, kDt).position;
  }
  EXPECT_EQ(h.state(), HomingState::FAILED);
  EXPECT_NEAR(n * kDt, 1.0, 0.02);
}

TEST(Homing, RefusedWhenToolIsLowOrNotReady)
{
  Rig r;
  std::string message;
  EXPECT_FALSE(r.core->start_homing(1.5, 1.0, message));               // not active
  r.activate();
  EXPECT_FALSE(r.core->start_homing(1.5, 1.0, message));               // brakes not released yet
  r.cycle(100);
  EXPECT_FALSE(r.core->start_homing(0.8, 1.0, message));
  EXPECT_NE(message.find("Raise the arm"), std::string::npos);
  EXPECT_FALSE(r.core->start_homing(std::numeric_limits<double>::quiet_NaN(), 1.0, message));
  EXPECT_FALSE(r.core->homing().running());
}

TEST(Homing, StopDuringHomingNeedsANewHoming)
{
  Rig r;
  r.activate();
  r.cycle(100);
  std::string message;
  ASSERT_TRUE(r.core->start_homing(1.5, 1.0, message));
  r.cycle(100);
  r.core->engage_brakes();
  EXPECT_EQ(r.core->homing().state(), HomingState::FAILED);
}

TEST(Rail, RejectedUntilHomedWhileTheArmMoves)
{
  Rig r;
  r.activate();
  r.cycle(100);
  const double before = r.bus->rail_position();
  r.core->set_command(0, 0.01, 0.1);
  r.core->set_command(1, 0.41, 0.0);
  r.cycle(100);
  EXPECT_TRUE(r.core->command_rejected(0));
  EXPECT_NEAR(r.bus->rail_position(), before, 1e-12);
  EXPECT_NEAR(r.core->position(1), 0.41, 1e-9);
}

TEST(Rail, SoftLimitsAndStaleCommands)
{
  Rig r;
  r.activate();
  r.cycle(100);
  r.core->set_command(0, 1.7, 0.0);                                    // a stale command from before homing
  r.home();
  ASSERT_TRUE(r.core->homed());
  r.cycle(50);
  EXPECT_TRUE(r.core->command_rejected(0));
  EXPECT_NEAR(r.core->position(0), 0.01, 1e-6);
  double x = 0.01;
  for (; x < 3.0; x += 0.004) {
    r.core->set_command(0, x, 0.8);
    r.cycle();
  }
  EXPECT_NEAR(r.core->position(0), 2.495, 1e-9);
  for (; x > -0.5; x -= 0.004) {
    r.core->set_command(0, x, -0.8);
    r.cycle();
  }
  EXPECT_NEAR(r.core->position(0), 0.005, 1e-9);
}

TEST(Rail, CloseStaleCommandIsNotFollowed)
{
  Rig r;
  r.activate();                                                        // command = 0, near the start position
  r.cycle(100);
  r.home();
  r.cycle(50);
  EXPECT_TRUE(r.core->command_rejected(0));
  EXPECT_NEAR(r.core->position(0), 0.01, 1e-6);
  r.core->set_command(0, 0.012, 0.0);                                  // a new command is followed
  r.cycle(5);
  EXPECT_NEAR(r.core->position(0), 0.012, 1e-9);
}

TEST(Rail, JumpsAreSpeedLimited)
{
  Rig r;
  r.activate();
  r.cycle(100);
  r.home();
  r.core->set_command(0, 0.011, 0.0);
  r.cycle(5);
  r.max_step = 0.0;
  r.core->set_command(0, 2.0, 0.0);
  r.cycle(20);
  EXPECT_LE(r.max_step, 1.5 + 1e-9);
}

TEST(Commands, NanHolds)
{
  Rig r;
  r.activate();
  r.cycle(100);
  r.core->set_command(1, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN());
  r.cycle(20);
  EXPECT_NEAR(r.core->position(1), 0.4, 1e-9);
}

TEST(TemplateBus, SaysItIsNotImplemented)
{
  TemplateBus bus("can0");
  std::string error;
  EXPECT_FALSE(bus.open({1}, error));
  EXPECT_NE(error.find("not implemented"), std::string::npos);
}
