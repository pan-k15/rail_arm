#include "robot_arm_hardware/mock_bus.hpp"

#include <cmath>
#include <utility>

namespace robot_arm_hardware
{
MockBus::MockBus(std::vector<double> start_turns, Rail rail, LoadFunction load)
: axes_(start_turns.size()), rail_(rail), load_(std::move(load)), turns_(start_turns),
  load_torque_(start_turns.size(), 0.0)
{
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    axes_[i].turns = start_turns[i];
  }
}

bool MockBus::open(const std::vector<int> & can_ids, std::string & error)
{
  if (can_ids.size() != axes_.size()) {
    error = "the mock bus has another number of axes";
    return false;
  }
  return true;
}

bool MockBus::enable(std::size_t i)
{
  axes_[i].enabled = true;
  events.push_back("enable " + std::to_string(i));
  return true;
}

bool MockBus::disable(std::size_t i)
{
  axes_[i].enabled = false;
  axes_[i].commanded = false;
  axes_[i].velocity = 0.0;
  events.push_back("disable " + std::to_string(i));
  return true;
}

bool MockBus::set_brake(std::size_t i, bool engaged)
{
  if (!engaged && !(axes_[i].enabled && axes_[i].commanded)) {
    ++releases_without_hold;
  }
  axes_[i].brake_on = engaged;
  events.push_back((engaged ? "brake_on " : "brake_off ") + std::to_string(i));
  return true;
}

bool MockBus::send(std::size_t i, const ActuatorCommand & command)
{
  Axis & a = axes_[i];
  if (!a.commanded) {
    events.push_back("hold " + std::to_string(i));
  }
  a.commanded = true;
  a.command = command;
  if (!a.enabled) {
    return true;
  }
  if (a.brake_on) {
    if (std::abs(command.position - a.turns) > 1e-9) {
      ++moves_with_brake_on;
    }
    return true;
  }
  a.turns = command.position;
  a.velocity = command.velocity;
  return true;
}

bool MockBus::receive(std::vector<ActuatorState> & states)
{
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    turns_[i] = axes_[i].turns;
  }
  if (load_) {
    load_(turns_, load_torque_);
  }
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    const Axis & a = axes_[i];
    // With the brake on, the brake carries the load
    states[i] = {a.turns, a.velocity, a.enabled && !a.brake_on ? load_torque_[i] : 0.0, !silent, false};
  }
  return !silent;
}

double MockBus::rail_position() const
{
  return rail_.start + axes_[rail_.axis].turns / rail_.turns_per_metre;
}

bool MockBus::homing_switch()
{
  switch (switch_mode) {
    case Switch::NEVER_CLOSES: return false;
    case Switch::STUCK_CLOSED: return true;
    default: return rail_position() <= 0.0;
  }
}
}  // namespace robot_arm_hardware
