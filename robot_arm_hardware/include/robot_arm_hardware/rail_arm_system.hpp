// ros2_control plugin for the rail and the arm. The logic is in RailArmCore; this class connects it to ROS.
#pragma once
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/rail_homing_state.hpp>
#include <robot_interfaces/srv/start_rail_homing.hpp>

#include "robot_arm_hardware/arm_model.hpp"
#include "robot_arm_hardware/rail_arm_core.hpp"

namespace robot_arm_hardware
{
class RailArmSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type = hardware_interface::return_type;

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  return_type prepare_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override;
  return_type read(const rclcpp::Time &, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time &, const rclcpp::Duration & period) override;

private:
  using HomingStateMsg = robot_interfaces::msg::RailHomingState;
  using StartHoming = robot_interfaces::srv::StartRailHoming;
  void load_params(const std::string & file);
  void start_homing(const StartHoming::Request & request, StartHoming::Response & response);
  void publish_homing();
  void stop_with_brakes();
  void log_brakes();

  std::mutex mutex_;                       // core_ is used by the control loop, the service and the timer
  std::unique_ptr<RailArmCore> core_;
  std::unique_ptr<ArmModel> model_;
  std::vector<AxisConfig> axes_;
  HomingConfig homing_;
  SafetyConfig safety_;
  std::string bus_, can_interface_, tcp_link_;
  double min_tcp_height_ = 0.0;
  double brake_engage_time_ = 0.0;
  double mock_rail_start_ = 0.0;
  std::vector<bool> brake_logged_;
  int last_homing_state_ = -1;

  rclcpp::Service<StartHoming>::SharedPtr homing_service_;
  rclcpp::Publisher<HomingStateMsg>::SharedPtr homing_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace robot_arm_hardware
