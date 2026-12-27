// Starting point for the real driver. The actuator models are not known yet, so no frame layout is guessed:
// open() fails with a clear message until the TODOs in template_bus.cpp are done.
#pragma once
#include <string>
#include <vector>

#include "robot_arm_hardware/actuator_bus.hpp"

namespace robot_arm_hardware
{
class TemplateBus : public ActuatorBus
{
public:
  explicit TemplateBus(std::string can_interface);
  ~TemplateBus() override;
  bool open(const std::vector<int> & can_ids, std::string & error) override;
  void close() override;
  bool enable(std::size_t axis) override;
  bool disable(std::size_t axis) override;
  bool set_brake(std::size_t axis, bool engaged) override;
  bool send(std::size_t axis, const ActuatorCommand & command) override;
  bool receive(std::vector<ActuatorState> & states) override;
  bool homing_switch() override;

private:
  std::string interface_;
  std::vector<int> can_ids_;
  int socket_ = -1;
};
}  // namespace robot_arm_hardware
