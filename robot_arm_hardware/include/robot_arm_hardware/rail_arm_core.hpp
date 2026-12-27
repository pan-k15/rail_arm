// Control logic of the rail and the arm without any ROS: brake order, homing, soft limits, comms watchdog.
#pragma once
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "robot_arm_hardware/actuator_bus.hpp"
#include "robot_arm_hardware/axis.hpp"
#include "robot_arm_hardware/rail_homing.hpp"

namespace robot_arm_hardware
{
struct SafetyConfig
{
  double comms_timeout = 0.05;       // s without feedback from any one axis
  int hold_cycles = 3;               // hold commands sent before a brake is released
  double brake_release_time = 0.05;  // s until a released brake is open and motion is allowed
  double sync_tolerance = 0.02;      // rad or m: a first command further away than this is not followed
};

// Joint positions in, joint efforts needed to hold them out. Same order as the axes.
using GravityFunction = std::function<void (const std::vector<double> &, std::vector<double> &)>;

class RailArmCore
{
public:
  RailArmCore(
    std::vector<AxisConfig> axes, HomingConfig homing, SafetyConfig safety,
    std::unique_ptr<ActuatorBus> bus, GravityFunction gravity);

  bool open(std::string & error);
  bool activate(std::string & error);      // starts the brake release; it completes in write()
  bool read(double dt, std::string & error);   // false on a fault or comms loss: brakes are engaged
  void write(double dt);

  // Brakes first. Then keep calling hold() for the brake engage time, then release_braked_axes().
  void engage_brakes();
  void hold();
  void release_braked_axes();              // torque off where a brake holds; other axes keep servo hold
  void shutdown();                         // brakes on, all torque off

  bool start_homing(double tool_height, double min_tool_height, std::string & message);

  void set_command(std::size_t axis, double position, double velocity);
  bool ready() const;                      // all brakes released, commands are followed
  bool active() const {return active_;}
  bool homed() const {return homing_.state() == HomingState::HOMED;}
  const RailHoming & homing() const {return homing_;}
  const std::vector<AxisConfig> & axes() const {return axes_;}
  double position(std::size_t axis) const {return axis_[axis].q;}
  double velocity(std::size_t axis) const {return axis_[axis].v;}
  double effort(std::size_t axis) const {return axis_[axis].effort;}
  bool brake_engaged(std::size_t axis) const {return axis_[axis].brake == Brake::ENGAGED;}
  // An axis that ignores its commands because they are too far away, or because the rail is not homed.
  bool command_rejected(std::size_t axis) const {return axis_[axis].rejected;}
  ActuatorBus & bus() {return *bus_;}

private:
  enum class Brake { ENGAGED, HOLD_COMMANDED, OPENING, RELEASED };
  struct Axis
  {
    double q = 0.0, v = 0.0, effort = 0.0;
    double command_q = 0.0, command_v = 0.0;
    double setpoint = 0.0;
    double silence = 0.0;             // s since the last feedback
    Brake brake = Brake::ENGAGED;
    int hold_count = 0;
    double opening = 0.0;
    bool synced = false;
    double stale_command = std::numeric_limits<double>::quiet_NaN();
    bool rejected = false;
  };
  void update_gravity();
  void send(std::size_t i, double velocity);
  void update_brake(std::size_t i, double dt);
  double follow_command(std::size_t i, double dt);

  std::vector<AxisConfig> axes_;
  SafetyConfig safety_;
  RailHoming homing_;
  std::unique_ptr<ActuatorBus> bus_;
  GravityFunction gravity_;
  std::vector<Axis> axis_;
  std::vector<ActuatorState> feedback_;
  std::vector<double> q_, gravity_effort_;
  bool active_ = false;
};
}  // namespace robot_arm_hardware
