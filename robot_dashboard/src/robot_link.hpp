// The dashboard's connection to the robot: topics in, services and actions out. It never sends a trajectory itself.
#pragma once

#include <functional>
#include <map>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <robot_interfaces/action/move_robot.hpp>
#include <robot_interfaces/action/rail_pick.hpp>
#include <robot_interfaces/msg/rail_homing_state.hpp>
#include <robot_interfaces/msg/vacuum_state.hpp>
#include <robot_interfaces/srv/get_robot_state.hpp>
#include <robot_interfaces/srv/start_rail_homing.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "robot_dashboard/view.hpp"

namespace robot_dashboard
{

class RobotLink : public rclcpp::Node, public Commands
{
public:
  explicit RobotLink(const std::string & robot);           // its namespace, empty if there is only one
  State state();

  void estop() override;
  void reset_estop() override;
  void clear_fault() override;
  void home_rail() override;
  void send_job(int from, int to, const std::string & item, int count) override;
  void cancel_jobs() override;
  void move_to(const std::string & pose, double speed) override;
  void cancel_move() override;
  void show_camera(bool on) override;

private:
  using Trigger = std_srvs::srv::Trigger;
  using Homing = robot_interfaces::srv::StartRailHoming;
  using GetState = robot_interfaces::srv::GetRobotState;
  using Pick = robot_interfaces::action::RailPick;
  using Move = robot_interfaces::action::MoveRobot;
  using Clock = std::chrono::steady_clock;

  void note(const std::string & text);
  void poll();
  void trigger(
    const rclcpp::Client<Trigger>::SharedPtr & client, const std::string & what, std::function<void(bool)> then = {});

  std::mutex mutex_;                      // for everything below that is not a ROS handle
  State state_;
  Clock::time_point joints_at_, vacuum_at_, robot_at_, asked_at_;
  bool asked_ = false;
  std::map<int, std::pair<Clock::time_point, std::string>> open_;     // calls without an answer yet
  int next_ = 0;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<robot_interfaces::msg::RailHomingState>::SharedPtr homing_;
  rclcpp::Subscription<robot_interfaces::msg::VacuumState>::SharedPtr vacuum_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr jobs_, safety_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_;
  rclcpp::Client<GetState>::SharedPtr get_state_;
  rclcpp::Client<Trigger>::SharedPtr estop_, reset_, clear_;
  rclcpp::Client<Homing>::SharedPtr home_;
  rclcpp_action::Client<Pick>::SharedPtr pick_;
  rclcpp_action::Client<Move>::SharedPtr move_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robot_dashboard
