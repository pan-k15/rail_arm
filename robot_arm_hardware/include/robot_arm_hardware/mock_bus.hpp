// Simulated actuators: perfect tracking, effort from a gravity model, a homing switch at rail position 0.
#pragma once
#include <functional>
#include <string>
#include <vector>

#include "robot_arm_hardware/actuator_bus.hpp"

namespace robot_arm_hardware
{
class MockBus : public ActuatorBus
{
public:
  // Motor torques that hold the given motor positions.
  using LoadFunction = std::function<void (const std::vector<double> &, std::vector<double> &)>;
  struct Rail
  {
    std::size_t axis = 0;
    double turns_per_metre = 1.0;     // signed: includes the direction
    double start = 0.5;               // true rail position when the motor reads 0, m. Unknown to the driver.
  };

  MockBus(std::vector<double> start_turns, Rail rail, LoadFunction load = {});

  bool open(const std::vector<int> & can_ids, std::string & error) override;
  void close() override {}
  bool enable(std::size_t axis) override;
  bool disable(std::size_t axis) override;
  bool set_brake(std::size_t axis, bool engaged) override;
  bool send(std::size_t axis, const ActuatorCommand & command) override;
  bool receive(std::vector<ActuatorState> & states) override;
  bool homing_switch() override;

  double rail_position() const;       // true position, m

  // For tests
  enum class Switch { WORKING, NEVER_CLOSES, STUCK_CLOSED };
  Switch switch_mode = Switch::WORKING;
  bool silent = false;                // no feedback, as with a broken cable
  std::vector<std::string> events;    // enable, disable, hold (first command), brake_on, brake_off
  int moves_with_brake_on = 0;        // must stay 0
  int releases_without_hold = 0;      // must stay 0

  struct Axis
  {
    double turns = 0.0, velocity = 0.0;
    ActuatorCommand command;
    bool enabled = false, brake_on = true, commanded = false;
  };
  const Axis & axis(std::size_t i) const {return axes_[i];}
  // Axes with a brake. Others start with brake_on = false.
  void set_has_brake(std::size_t axis, bool has_brake) {axes_[axis].brake_on = has_brake;}

private:
  std::vector<Axis> axes_;
  Rail rail_;
  LoadFunction load_;
  std::vector<double> turns_, load_torque_;
};
}  // namespace robot_arm_hardware
