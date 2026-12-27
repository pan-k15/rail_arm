#include "robot_arm_hardware/rail_arm_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <yaml-cpp/yaml.h>

#include "robot_arm_hardware/mock_bus.hpp"
#include "robot_arm_hardware/template_bus.hpp"

namespace robot_arm_hardware
{
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;

void RailArmSystem::load_params(const std::string & file)
{
  const YAML::Node root = YAML::LoadFile(file);
  axes_.clear();
  for (const auto & joint : info_.joints) {
    const YAML::Node n = root["axes"][joint.name];
    if (!n) {
      throw std::runtime_error("no parameters for " + joint.name);
    }
    AxisConfig a;
    a.name = joint.name;
    a.can_id = n["can_id"].as<int>();
    a.gear_ratio = n["gear_ratio"].as<double>();
    a.direction = n["direction"].as<double>();
    a.zero_offset = n["zero_offset"].as<double>();
    a.lower = n["lower"].as<double>();
    a.upper = n["upper"].as<double>();
    a.max_velocity = n["max_velocity"].as<double>();
    a.has_brake = n["has_brake"].as<bool>();
    if (n["travel_per_pinion_turn"]) {
      a.is_rail = true;
      a.travel_per_pinion_turn = n["travel_per_pinion_turn"].as<double>();
    }
    if (std::abs(a.direction) != 1.0 || a.gear_ratio <= 0.0 || a.lower >= a.upper || a.max_velocity <= 0.0 ||
      (a.is_rail && a.travel_per_pinion_turn <= 0.0))
    {
      throw std::runtime_error("bad parameters for " + joint.name);
    }
    const auto limits = info_.limits.find(joint.name);
    if (limits != info_.limits.end() &&
      (a.lower < limits->second.min_position - 1e-4 || a.upper > limits->second.max_position + 1e-4 ||
      a.max_velocity > limits->second.max_velocity + 1e-4))
    {
      throw std::runtime_error("limits of " + joint.name + " are wider than in the URDF");
    }
    axes_.push_back(a);
  }
  if (std::count_if(axes_.begin(), axes_.end(), [](const AxisConfig & a) {return a.is_rail;}) != 1) {
    throw std::runtime_error("exactly one axis needs travel_per_pinion_turn (the rail)");
  }
  const YAML::Node h = root["homing"];
  homing_.seek_velocity = h["seek_velocity"].as<double>();
  homing_.approach_velocity = h["approach_velocity"].as<double>();
  homing_.backoff_distance = h["backoff_distance"].as<double>();
  homing_.max_switch_travel = h["max_switch_travel"].as<double>();
  homing_.start_position = h["start_position"].as<double>();
  homing_.max_travel = h["max_travel"].as<double>();
  homing_.timeout = h["timeout"].as<double>();
  tcp_link_ = h["tcp_link"].as<std::string>();
  min_tcp_height_ = h["min_tcp_height"].as<double>();
  const YAML::Node s = root["safety"];
  safety_.comms_timeout = s["comms_timeout"].as<double>();
  safety_.hold_cycles = s["hold_cycles"].as<int>();
  safety_.brake_release_time = s["brake_release_time"].as<double>();
  safety_.sync_tolerance = s["sync_tolerance"].as<double>();
  brake_engage_time_ = s["brake_engage_time"].as<double>();
  can_interface_ = root["can_interface"].as<std::string>();
  mock_rail_start_ = root["mock"]["rail_start"].as<double>();
}

RailArmSystem::CallbackReturn RailArmSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto get = [this](const std::string & key) {
      const auto it = info_.hardware_parameters.find(key);
      return it == info_.hardware_parameters.end() ? std::string() : it->second;
    };
  bus_ = get("bus");
  if (bus_ != "mock" && bus_ != "template") {
    RCLCPP_ERROR(get_logger(), "unknown bus '%s': use mock or template", bus_.c_str());
    return CallbackReturn::ERROR;
  }
  std::string file = get("params_file");
  try {
    if (file.empty()) {
      file = ament_index_cpp::get_package_share_directory("robot_arm_hardware") + "/config/hardware.yaml";
    }
    load_params(file);
    std::vector<std::string> names;
    for (const auto & a : axes_) {
      names.push_back(a.name);
    }
    model_ = std::make_unique<ArmModel>(info_.original_xml, names);
    if (std::isnan(model_->height(tcp_link_, std::vector<double>(axes_.size(), 0.0)))) {
      throw std::runtime_error("homing.tcp_link " + tcp_link_ + " is not in the URDF");
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "%s: %s", file.c_str(), e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

RailArmSystem::CallbackReturn RailArmSystem::on_configure(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  std::unique_ptr<ActuatorBus> bus;
  if (bus_ == "mock") {
    std::vector<double> start;
    MockBus::Rail rail;
    for (std::size_t i = 0; i < axes_.size(); ++i) {
      start.push_back(axes_[i].is_rail ? 0.0 : axes_[i].to_turns(0.0));
      if (axes_[i].is_rail) {
        rail = {i, axes_[i].direction * axes_[i].turns_per_unit(), mock_rail_start_};
      }
    }
    auto load = [this, q = std::vector<double>(axes_.size()), e = std::vector<double>(axes_.size())](
      const std::vector<double> & turns, std::vector<double> & torque) mutable {
        for (std::size_t i = 0; i < axes_.size(); ++i) {
          q[i] = axes_[i].from_turns(turns[i]);
        }
        model_->gravity(q, e);
        for (std::size_t i = 0; i < axes_.size(); ++i) {
          torque[i] = axes_[i].effort_to_motor(e[i]);
        }
      };
    auto mock = std::make_unique<MockBus>(start, rail, load);
    for (std::size_t i = 0; i < axes_.size(); ++i) {
      mock->set_has_brake(i, axes_[i].has_brake);
    }
    bus = std::move(mock);
  } else {
    bus = std::make_unique<TemplateBus>(can_interface_);
  }
  core_ = std::make_unique<RailArmCore>(
    axes_, homing_, safety_, std::move(bus),
    [this](const std::vector<double> & q, std::vector<double> & e) {model_->gravity(q, e);});
  std::string error;
  if (!core_->open(error)) {
    RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    core_.reset();
    return CallbackReturn::ERROR;
  }
  brake_logged_.assign(axes_.size(), true);
  last_homing_state_ = -1;

  if (const auto node = get_node(); node && !homing_service_) {
    homing_publisher_ = node->create_publisher<HomingStateMsg>(
      "/rail_homing/state", rclcpp::QoS(1).transient_local());
    homing_service_ = node->create_service<StartHoming>(
      "/rail_homing/start",
      [this](const StartHoming::Request::SharedPtr request, StartHoming::Response::SharedPtr response) {
        start_homing(*request, *response);
      });
    timer_ = node->create_wall_timer(std::chrono::milliseconds(50), [this]() {publish_homing();});
  }
  return CallbackReturn::SUCCESS;
}

RailArmSystem::CallbackReturn RailArmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  std::string error;
  if (!core_->activate(error)) {
    RCLCPP_ERROR(get_logger(), "cannot activate: %s", error.c_str());
    return CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    set_state(axes_[i].name + "/" + HW_IF_POSITION, core_->position(i));
    set_state(axes_[i].name + "/" + HW_IF_VELOCITY, 0.0);
    set_state(axes_[i].name + "/" + HW_IF_EFFORT, 0.0);
    set_command(axes_[i].name + "/" + HW_IF_POSITION, core_->position(i));
    set_command(axes_[i].name + "/" + HW_IF_VELOCITY, 0.0);
  }
  RCLCPP_INFO(get_logger(), "active on the %s bus, holding position; brakes are being released", bus_.c_str());
  return CallbackReturn::SUCCESS;
}

void RailArmSystem::stop_with_brakes()
{
  // The servos carry the load until the brakes are closed. This is after the control loop has let go,
  // so a short wait is fine here.
  core_->engage_brakes();
  log_brakes();
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(brake_engage_time_);
  while (std::chrono::steady_clock::now() < end) {
    core_->hold();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  core_->release_braked_axes();
}

RailArmSystem::CallbackReturn RailArmSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  stop_with_brakes();
  RCLCPP_INFO(get_logger(), "deactivated: brakes on, axes without a brake keep their servo hold");
  return CallbackReturn::SUCCESS;
}

RailArmSystem::CallbackReturn RailArmSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (core_) {
    core_->shutdown();
    core_->bus().close();
    core_.reset();
  }
  return CallbackReturn::SUCCESS;
}

RailArmSystem::CallbackReturn RailArmSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (core_) {
    if (core_->active()) {
      stop_with_brakes();
    }
    core_->shutdown();
    core_->bus().close();
    core_.reset();
  }
  return CallbackReturn::SUCCESS;
}

RailArmSystem::CallbackReturn RailArmSystem::on_error(const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (core_) {
    stop_with_brakes();
    core_->bus().close();
    core_.reset();
    RCLCPP_ERROR(get_logger(), "stopped on an error: brakes on. The rail must be homed again.");
  }
  return CallbackReturn::SUCCESS;
}

RailArmSystem::return_type RailArmSystem::prepare_command_mode_switch(
  const std::vector<std::string> & start, const std::vector<std::string> &)
{
  // Velocity is a feed-forward for position, not a mode of its own.
  for (const auto & a : axes_) {
    const auto has = [&](const char * type) {
        return std::find(start.begin(), start.end(), a.name + "/" + type) != start.end();
      };
    if (has(HW_IF_VELOCITY) && !has(HW_IF_POSITION)) {
      RCLCPP_ERROR(get_logger(), "%s: claim position together with velocity", a.name.c_str());
      return return_type::ERROR;
    }
  }
  return return_type::OK;
}

RailArmSystem::return_type RailArmSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!core_) {
    return return_type::OK;
  }
  std::string error;
  const bool ok = core_->read(period.seconds(), error);
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    set_state(axes_[i].name + "/" + HW_IF_POSITION, core_->position(i));
    set_state(axes_[i].name + "/" + HW_IF_VELOCITY, core_->velocity(i));
    set_state(axes_[i].name + "/" + HW_IF_EFFORT, core_->effort(i));
  }
  if (!ok) {
    RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    return return_type::ERROR;
  }
  return return_type::OK;
}

RailArmSystem::return_type RailArmSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!core_ || !core_->active()) {
    return return_type::OK;
  }
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    core_->set_command(
      i, get_command<double>(axes_[i].name + "/" + HW_IF_POSITION),
      get_command<double>(axes_[i].name + "/" + HW_IF_VELOCITY));
  }
  core_->write(period.seconds());
  log_brakes();
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    if (core_->command_rejected(i)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "%s: command ignored, %s", axes_[i].name.c_str(),
        axes_[i].is_rail && !core_->homed() ? "the rail is not homed" :
        "it is too far from the current position. Start a new trajectory from here.");
    }
  }
  return return_type::OK;
}

void RailArmSystem::log_brakes()
{
  for (std::size_t i = 0; i < axes_.size(); ++i) {
    if (axes_[i].has_brake && core_->brake_engaged(i) != brake_logged_[i]) {
      brake_logged_[i] = core_->brake_engaged(i);
      RCLCPP_INFO(
        get_logger(), "%s: %s", axes_[i].name.c_str(),
        brake_logged_[i] ? "brake on" : "holding, brake release started");
    }
  }
}

void RailArmSystem::start_homing(const StartHoming::Request & request, StartHoming::Response & response)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  response.accepted = false;
  if (!core_) {
    response.message = "refused: the hardware is not configured";
  } else if (bus_ != "mock" && !request.operator_confirmed) {
    response.message = "refused: the operator must confirm that the rail is clear";
  } else {
    std::vector<double> q;
    for (std::size_t i = 0; i < axes_.size(); ++i) {
      q.push_back(core_->position(i));
    }
    response.accepted = core_->start_homing(model_->height(tcp_link_, q), min_tcp_height_, response.message);
  }
  RCLCPP_INFO(get_logger(), "rail homing: %s", response.message.c_str());
}

void RailArmSystem::publish_homing()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  const int state = core_ ? static_cast<int>(core_->homing().state()) : 0;
  if (state == last_homing_state_) {
    return;
  }
  last_homing_state_ = state;
  HomingStateMsg msg;
  msg.header.stamp = get_clock()->now();
  msg.state = static_cast<uint8_t>(state);
  msg.homed = state == HomingStateMsg::HOMED;
  msg.message = core_ ? core_->homing().message() : "not homed";
  RCLCPP_INFO(get_logger(), "rail homing: %s", msg.message.c_str());
  homing_publisher_->publish(msg);
}
}  // namespace robot_arm_hardware

PLUGINLIB_EXPORT_CLASS(robot_arm_hardware::RailArmSystem, hardware_interface::SystemInterface)
