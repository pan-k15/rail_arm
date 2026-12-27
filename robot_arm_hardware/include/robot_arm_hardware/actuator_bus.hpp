// Actuator protocol behind one interface. Everything here is in motor units: turns, turns/s, Nm at the motor.
#pragma once
#include <cstddef>
#include <string>
#include <vector>

namespace robot_arm_hardware
{
struct ActuatorCommand
{
  double position = 0.0;     // turns
  double velocity = 0.0;     // turns/s, feed-forward
  double torque_ff = 0.0;    // Nm, gravity feed-forward. Always separate, never part of position.
};

struct ActuatorState
{
  double position = 0.0;
  double velocity = 0.0;
  double torque = 0.0;
  bool fresh = false;        // new feedback arrived since the last receive()
  bool fault = false;
};

class ActuatorBus
{
public:
  virtual ~ActuatorBus() = default;
  // Fill error and return false when the bus cannot be used.
  virtual bool open(const std::vector<int> & can_ids, std::string & error) = 0;
  virtual void close() = 0;
  virtual bool enable(std::size_t axis) = 0;
  virtual bool disable(std::size_t axis) = 0;
  virtual bool set_brake(std::size_t axis, bool engaged) = 0;
  virtual bool send(std::size_t axis, const ActuatorCommand & command) = 0;
  // Never blocks. One entry per axis.
  virtual bool receive(std::vector<ActuatorState> & states) = 0;
  virtual bool homing_switch() = 0;
};
}  // namespace robot_arm_hardware
