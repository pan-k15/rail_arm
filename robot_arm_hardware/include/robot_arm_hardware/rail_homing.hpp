// Rail homing as a state machine. update() is called once per control cycle and never waits.
#pragma once
#include <string>

namespace robot_arm_hardware
{
// Same values as robot_interfaces/msg/RailHomingState.
enum class HomingState { NOT_HOMED = 0, SEEKING, BACKING_OFF, APPROACHING, MOVING_TO_START, HOMED, FAILED };

struct HomingConfig
{
  double seek_velocity = 0.05;
  double approach_velocity = 0.01;
  double backoff_distance = 0.02;    // travelled after the switch has opened
  double max_switch_travel = 0.10;   // the switch must open within this distance
  double start_position = 0.01;
  double max_travel = 2.6;           // seeking further than this means the switch does not work
  double timeout = 90.0;
};

struct HomingOutput
{
  double position;     // rail setpoint in the caller's (not yet homed) frame, m
  double velocity;     // m/s
};

class RailHoming
{
public:
  explicit RailHoming(const HomingConfig & config = {})
  : config_(config) {}
  void start(double position);
  HomingOutput update(double measured_position, bool switch_active, double dt);
  void abort(const std::string & reason);
  bool running() const;
  HomingState state() const {return state_;}
  const std::string & message() const {return message_;}
  double switch_position() const {return switch_position_;}   // valid from MOVING_TO_START on

private:
  void enter(HomingState next, double position, const std::string & message);
  HomingConfig config_;
  HomingState state_ = HomingState::NOT_HOMED;
  std::string message_ = "not homed";
  double setpoint_ = 0.0;
  double state_start_ = 0.0;
  double switch_opened_at_ = 0.0;
  bool switch_opened_ = false;
  double switch_position_ = 0.0;
  double elapsed_ = 0.0;
};
}  // namespace robot_arm_hardware
