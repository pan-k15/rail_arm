#include "robot_arm_hardware/rail_arm_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace robot_arm_hardware
{
RailArmCore::RailArmCore(
  std::vector<AxisConfig> axes, HomingConfig homing, SafetyConfig safety,
  std::unique_ptr<ActuatorBus> bus, GravityFunction gravity)
: axes_(std::move(axes)), safety_(safety), homing_(homing), bus_(std::move(bus)), gravity_(std::move(gravity)),
  axis_(axes_.size()), feedback_(axes_.size()), q_(axes_.size(), 0.0), gravity_effort_(axes_.size(), 0.0)
{
}

bool RailArmCore::open(std::string & error)
{
  std::vector<int> ids;
  for (const auto & a : axes_) {
    ids.push_back(a.can_id);
  }
  return bus_->open(ids, error);
}

bool RailArmCore::activate(std::string & error)
{
  if (!bus_->receive(feedback_)) {
    error = "no feedback from the bus";
    return false;
  }
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    if (!feedback_[i].fresh || feedback_[i].fault) {
      error = axes_[i].name + (feedback_[i].fault ? " reports a fault" : " sends no feedback");
      return false;
    }
  }
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    Axis & a = axis_[i];
    a = Axis{};
    a.q = a.setpoint = a.command_q = axes_[i].from_turns(feedback_[i].position);
  }
  active_ = true;
  update_gravity();
  // The hold command goes out before the axis is enabled, so it starts holding where it stands.
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    send(i, 0.0);
    if (!bus_->enable(i)) {
      error = axes_[i].name + " cannot be enabled";
      shutdown();
      return false;
    }
  }
  return true;
}

bool RailArmCore::read(double dt, std::string & error)
{
  const bool ok = bus_->receive(feedback_);
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    Axis & a = axis_[i];
    if (!ok || !feedback_[i].fresh) {
      a.silence += dt;
      if (active_ && a.silence > safety_.comms_timeout) {
        error = axes_[i].name + ": no feedback, comms lost";
      }
      continue;
    }
    a.silence = 0.0;
    a.q = axes_[i].from_turns(feedback_[i].position);
    a.v = axes_[i].rate_from_turns(feedback_[i].velocity);
    a.effort = axes_[i].effort_from_motor(feedback_[i].torque);
    if (active_ && feedback_[i].fault) {
      error = axes_[i].name + ": actuator fault";
    }
  }
  if (!error.empty()) {
    engage_brakes();
    return false;
  }
  return true;
}

void RailArmCore::update_gravity()
{
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    q_[i] = axis_[i].q;
  }
  if (gravity_) {
    gravity_(q_, gravity_effort_);
  }
}

void RailArmCore::send(std::size_t i, double velocity)
{
  bus_->send(
    i, {axes_[i].to_turns(axis_[i].setpoint), axes_[i].rate_to_turns(velocity),
      axes_[i].effort_to_motor(gravity_effort_[i])});
}

void RailArmCore::update_brake(std::size_t i, double dt)
{
  Axis & a = axis_[i];
  switch (a.brake) {
    case Brake::ENGAGED:
      a.brake = Brake::HOLD_COMMANDED;
      a.hold_count = 0;
      break;
    case Brake::HOLD_COMMANDED:
      // Each earlier cycle has sent the hold position and the gravity torque.
      if (++a.hold_count >= safety_.hold_cycles && a.silence == 0.0) {
        if (!axes_[i].has_brake) {
          a.brake = Brake::RELEASED;
        } else if (bus_->set_brake(i, false)) {
          a.brake = Brake::OPENING;
          a.opening = 0.0;
        }
      }
      break;
    case Brake::OPENING:
      a.opening += dt;
      if (a.opening >= safety_.brake_release_time) {
        a.brake = Brake::RELEASED;
      }
      break;
    case Brake::RELEASED:
      break;
  }
}

double RailArmCore::follow_command(std::size_t i, double dt)
{
  Axis & a = axis_[i];
  const AxisConfig & c = axes_[i];
  if (!std::isfinite(a.command_q)) {
    a.synced = false;
    a.rejected = false;
    return 0.0;
  }
  const double off = std::abs(a.command_q - a.setpoint);
  if (c.is_rail && !homed()) {
    a.synced = false;
    a.rejected = off > 1e-3;
    return 0.0;
  }
  // A command left over from before homing refers to the old zero, however close it looks.
  const bool stale = a.command_q == a.stale_command && off > 1e-6;
  if (stale || (!a.synced && off > safety_.sync_tolerance)) {
    a.rejected = true;
    return 0.0;
  }
  a.synced = true;
  a.rejected = false;
  a.stale_command = std::numeric_limits<double>::quiet_NaN();
  const double goal = std::clamp(a.command_q, c.lower, c.upper);
  // 1.5: leaves room for control cycles of uneven length
  const double step = 1.5 * c.max_velocity * dt;
  const double next = a.setpoint + std::clamp(goal - a.setpoint, -step, step);
  const bool limited = std::abs(next - a.command_q) > 1e-9;
  a.setpoint = next;
  if (limited || !std::isfinite(a.command_v)) {
    return 0.0;
  }
  return std::clamp(a.command_v, -c.max_velocity, c.max_velocity);
}

void RailArmCore::write(double dt)
{
  if (!active_) {
    return;
  }
  update_gravity();
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    Axis & a = axis_[i];
    double v = 0.0;
    if (a.brake != Brake::RELEASED) {
      update_brake(i, dt);
    } else if (axes_[i].is_rail && homing_.running()) {
      const HomingOutput out = homing_.update(a.q, bus_->homing_switch(), dt);
      a.setpoint = out.position;
      v = out.velocity;
      if (homed()) {
        // From here on 0 is the switch position. The motor itself does not move.
        const double shift = homing_.switch_position();
        axes_[i].zero_offset -= shift;
        a.q -= shift;
        a.setpoint -= shift;
        a.synced = false;
        a.stale_command = a.command_q;
      }
    } else {
      v = follow_command(i, dt);
    }
    send(i, v);
  }
}

void RailArmCore::engage_brakes()
{
  active_ = false;
  if (homing_.running()) {
    homing_.abort("stopped during homing");
  }
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    if (axes_[i].has_brake) {
      bus_->set_brake(i, true);
    }
    axis_[i].brake = Brake::ENGAGED;
  }
}

void RailArmCore::hold()
{
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    send(i, 0.0);
  }
}

void RailArmCore::release_braked_axes()
{
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    if (axes_[i].has_brake) {
      bus_->disable(i);
    }
  }
}

void RailArmCore::shutdown()
{
  engage_brakes();
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    bus_->disable(i);
  }
}

bool RailArmCore::start_homing(double tool_height, double min_tool_height, std::string & message)
{
  if (!ready()) {
    message = "refused: the hardware is not active or the brakes are still engaged";
    return false;
  }
  if (homing_.running()) {
    message = "refused: homing is already running";
    return false;
  }
  if (!(tool_height >= min_tool_height)) {
    message = "refused: the tool is at " + std::to_string(tool_height) + " m, below the clear height of " +
      std::to_string(min_tool_height) + " m. Raise the arm by hand, then start homing again.";
    return false;
  }
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    if (axes_[i].is_rail) {
      homing_.start(axis_[i].setpoint);
      message = "homing started";
      return true;
    }
  }
  message = "refused: there is no rail axis";
  return false;
}

void RailArmCore::set_command(std::size_t axis, double position, double velocity)
{
  axis_[axis].command_q = position;
  axis_[axis].command_v = velocity;
}

bool RailArmCore::ready() const
{
  return active_ && std::all_of(
    axis_.begin(), axis_.end(), [](const Axis & a) {return a.brake == Brake::RELEASED;});
}
}  // namespace robot_arm_hardware
