#include "robot_arm_hardware/rail_homing.hpp"

#include <algorithm>
#include <cmath>

namespace robot_arm_hardware
{
void RailHoming::enter(HomingState next, double position, const std::string & message)
{
  state_ = next;
  state_start_ = position;
  setpoint_ = position;
  switch_opened_ = false;
  message_ = message;
}

void RailHoming::start(double position)
{
  elapsed_ = 0.0;
  enter(HomingState::SEEKING, position, "seeking the switch");
}

void RailHoming::abort(const std::string & reason)
{
  state_ = HomingState::FAILED;
  message_ = reason;
}

bool RailHoming::running() const
{
  return state_ == HomingState::SEEKING || state_ == HomingState::BACKING_OFF ||
         state_ == HomingState::APPROACHING || state_ == HomingState::MOVING_TO_START;
}

HomingOutput RailHoming::update(double x, bool on_switch, double dt)
{
  if (!running()) {
    return {setpoint_, 0.0};
  }
  elapsed_ += dt;
  if (elapsed_ > config_.timeout) {
    enter(HomingState::FAILED, x, "homing timed out");
    return {setpoint_, 0.0};
  }

  double v = 0.0;
  switch (state_) {
    case HomingState::SEEKING:
      if (on_switch) {
        enter(HomingState::BACKING_OFF, x, "backing off the switch");
      } else if (state_start_ - x > config_.max_travel) {
        enter(HomingState::FAILED, x, "switch not found within the travel limit");
      } else {
        v = -config_.seek_velocity;
      }
      break;
    case HomingState::BACKING_OFF:
      if (!on_switch && !switch_opened_) {
        switch_opened_ = true;
        switch_opened_at_ = x;
      } else if (on_switch) {
        switch_opened_ = false;
      }
      if (on_switch && x - state_start_ > config_.max_switch_travel) {
        enter(HomingState::FAILED, x, "switch does not open: stuck or wired wrong");
      } else if (switch_opened_ && x - switch_opened_at_ >= config_.backoff_distance) {
        enter(HomingState::APPROACHING, x, "approaching the switch slowly");
      } else {
        v = config_.seek_velocity;
      }
      break;
    case HomingState::APPROACHING:
      if (on_switch) {
        switch_position_ = x;
        enter(HomingState::MOVING_TO_START, x, "zero set, moving to the start position");
      } else if (state_start_ - x > 2.0 * config_.backoff_distance + config_.max_switch_travel) {
        enter(HomingState::FAILED, x, "switch did not close again on the slow approach");
      } else {
        v = -config_.approach_velocity;
      }
      break;
    case HomingState::MOVING_TO_START: {
        const double goal = switch_position_ + config_.start_position;
        if (std::abs(setpoint_ - goal) < 1e-9 && std::abs(x - goal) < 1e-3) {
          enter(HomingState::HOMED, goal, "homed");
        } else {
          const double step = config_.approach_velocity * dt;
          setpoint_ += std::clamp(goal - setpoint_, -step, step);
          return {setpoint_, std::abs(setpoint_ - goal) < 1e-9 ? 0.0 : config_.approach_velocity};
        }
        break;
      }
    default:
      break;
  }
  setpoint_ += v * dt;
  return {setpoint_, v};
}
}  // namespace robot_arm_hardware
