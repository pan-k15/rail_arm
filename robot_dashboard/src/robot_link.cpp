#include "robot_link.hpp"

#include <ctime>

#include <cv_bridge/cv_bridge.hpp>

namespace robot_dashboard
{

using namespace std::chrono_literals;

RobotLink::RobotLink(const std::string & robot)
: Node("robot_dashboard", robot)
{
  const auto latched = rclcpp::QoS(1).transient_local();
  joints_ = create_subscription<sensor_msgs::msg::JointState>("joint_states", 10,
      [this](const sensor_msgs::msg::JointState & m) {
        const std::lock_guard lock(mutex_);
        joints_at_ = Clock::now();
        for (size_t i = 0; i < std::min(m.name.size(), m.position.size()); ++i) {
          if (m.name[i] == "rail_joint") {
            state_.rail = m.position[i];
          } else if (m.name[i].size() == 6 && m.name[i].rfind("joint", 0) == 0 && m.name[i][5] >= '1' && m.name[i][5] <= '6') {
            state_.joints[m.name[i][5] - '1'] = m.position[i];
          }
        }
      });
  homing_ = create_subscription<robot_interfaces::msg::RailHomingState>("rail_homing/state", latched,
      [this](const robot_interfaces::msg::RailHomingState & m) {
        const std::lock_guard lock(mutex_);
        state_.homed = m.homed;
        state_.homing = m.message;
      });
  vacuum_ = create_subscription<robot_interfaces::msg::VacuumState>("vacuum/state", 10,
      [this](const robot_interfaces::msg::VacuumState & m) {
        const std::lock_guard lock(mutex_);
        vacuum_at_ = Clock::now();
        state_.pressure = m.pressure_kpa;
        state_.gripped = m.gripped;
      });
  jobs_ = create_subscription<std_msgs::msg::String>("rail/status", latched, [this](const std_msgs::msg::String & m) {
        const std::lock_guard lock(mutex_);
        if (!read_jobs(m.data, state_)) {
          RCLCPP_WARN_ONCE(get_logger(), "/rail/status cannot be read");
        }
      });
  safety_ = create_subscription<std_msgs::msg::String>("safety/state", latched, [this](const std_msgs::msg::String & m) {
        const std::lock_guard lock(mutex_);
        if (!read_safety(m.data, state_)) {
          RCLCPP_WARN_ONCE(get_logger(), "/safety/state cannot be read");
        } else if (state_.estop) {
          state_.alarm.clear();
        }
      });
  get_state_ = create_client<GetState>("robot/get_state");
  estop_ = create_client<Trigger>("safety/estop");
  reset_ = create_client<Trigger>("safety/reset");
  clear_ = create_client<Trigger>("rail/clear_fault");
  home_ = create_client<Homing>("rail_homing/start");
  pick_ = rclcpp_action::create_client<Pick>(this, "rail_pick");
  move_ = rclcpp_action::create_client<Move>(this, "robot/move");
  timer_ = create_wall_timer(200ms, [this] {poll();});
}

State RobotLink::state()
{
  const std::lock_guard lock(mutex_);
  const auto now = Clock::now();
  State out = state_;
  out.joints_online = now - joints_at_ < 1s;
  out.vacuum_online = now - vacuum_at_ < 2s;
  out.robot_online = now - robot_at_ < 2s;
  return out;
}

void RobotLink::note(const std::string & text)      // with the mutex held
{
  const auto now = std::time(nullptr);
  char at[16];
  std::strftime(at, sizeof(at), "%H:%M:%S  ", std::localtime(&now));
  state_.log.push_back(at + text);
  if (state_.log.size() > 100) {
    state_.log.pop_front();
  }
  RCLCPP_INFO(get_logger(), "%s", text.c_str());
}

void RobotLink::poll()
{
  const std::lock_guard lock(mutex_);
  const auto now = Clock::now();
  state_.jobs_online = count_publishers("rail/status") > 0;
  if (count_publishers("safety/state") == 0) {     // the last message of a safety monitor that is gone
    state_.estop = false;
    state_.speed = 0.0;
    state_.speed_reason = "no safety monitor";
  }
  for (auto i = open_.begin(); i != open_.end(); ) {
    if (now < i->second.first) {
      ++i;
      continue;
    }
    note(i->second.second + ": no answer");
    if (i->second.second == "E-stop") {
      state_.alarm = "No answer. Use the button on the machine!";
    }
    i = open_.erase(i);
  }
  if ((asked_ && now - asked_at_ < 2s) || !get_state_->service_is_ready()) {
    return;
  }
  asked_ = true;
  asked_at_ = now;
  get_state_->prune_pending_requests();
  get_state_->async_send_request(std::make_shared<GetState::Request>(), [this](rclcpp::Client<GetState>::SharedFuture f) {
      const auto r = f.get();
      const std::lock_guard lock2(mutex_);
      asked_ = false;
      robot_at_ = Clock::now();
      state_.ready = r->ready;
      state_.busy_reason = r->busy_reason;
      state_.poses = r->named_poses;
      state_.tcp = {r->tool.x, r->tool.y, r->tool.z};
    });
}

void RobotLink::trigger(
  const rclcpp::Client<Trigger>::SharedPtr & client, const std::string & what, std::function<void(bool)> then)
{
  int id;
  {
    const std::lock_guard lock(mutex_);
    if (!client->service_is_ready()) {
      note(what + ": NOT sent, the service is not there");
      if (then) {
        then(false);
      }
      return;
    }
    id = next_++;
    open_[id] = {Clock::now() + (client == clear_ ? 60s : 6s), what};      // clearing a fault moves the arm to stow
  }
  client->async_send_request(std::make_shared<Trigger::Request>(),
    [this, what, id, then](rclcpp::Client<Trigger>::SharedFuture f) {
      const auto r = f.get();
      const std::lock_guard lock(mutex_);
      open_.erase(id);
      note(what + ": " + (r->message.empty() ? (r->success ? "done" : "failed") : r->message));
      if (then) {
        then(r->success);
      }
    });
}

void RobotLink::estop()
{
  trigger(estop_, "E-stop", [this](bool ok) {
      state_.alarm = ok ? "" : "The e-stop failed. Use the button on the machine!";
    });
}

void RobotLink::reset_estop()
{
  trigger(reset_, "Reset", [this](bool ok) {
      if (ok) {
        state_.alarm.clear();
      }
    });
}

void RobotLink::clear_fault()
{
  trigger(clear_, "Clear fault");
}

void RobotLink::home_rail()
{
  auto request = std::make_shared<Homing::Request>();
  request->operator_confirmed = true;               // the button asks twice
  if (!home_->service_is_ready()) {
    const std::lock_guard lock(mutex_);
    note("Home rail: NOT sent, the service is not there");
    return;
  }
  home_->async_send_request(request, [this](rclcpp::Client<Homing>::SharedFuture f) {
      const std::lock_guard lock(mutex_);
      note("Home rail: " + (f.get()->accepted ? std::string("started") : "refused, " + f.get()->message));
    });
}

void RobotLink::send_job(int from, int to, const std::string & item, int count)
{
  Pick::Goal goal;
  goal.from_station = from;
  goal.to_station = to;
  goal.item_class = item;
  goal.count = count;
  const std::string what = cv::format("Job %d x %s, %d -> %d", count, item.c_str(), from, to);
  if (!pick_->action_server_is_ready()) {
    const std::lock_guard lock(mutex_);
    note(what + ": NOT sent, no job server");
    return;
  }
  rclcpp_action::Client<Pick>::SendGoalOptions options;
  options.goal_response_callback = [this, what](const rclcpp_action::ClientGoalHandle<Pick>::SharedPtr & handle) {
      const std::lock_guard lock(mutex_);
      note(what + (handle ? ": accepted" : ": refused by the job server"));
    };
  options.result_callback = [this, what](const rclcpp_action::ClientGoalHandle<Pick>::WrappedResult & r) {
      const std::lock_guard lock(mutex_);
      note(what + ": " + (r.result ? r.result->message : "no result"));
    };
  pick_->async_send_goal(goal, options);
}

void RobotLink::cancel_jobs()
{
  {
    const std::lock_guard lock(mutex_);
    note("Cancelling all jobs");
  }
  pick_->async_cancel_all_goals();
}

void RobotLink::move_to(const std::string & pose, double speed)
{
  Move::Goal goal;
  goal.named_pose = pose;
  goal.speed = speed;
  {
    const std::lock_guard lock(mutex_);
    if (!move_->action_server_is_ready()) {
      note("Move to " + pose + ": NOT sent, no action server");
      return;
    }
    state_.moving = true;
    state_.progress = 0.0;
  }
  rclcpp_action::Client<Move>::SendGoalOptions options;
  options.goal_response_callback = [this, pose](const rclcpp_action::ClientGoalHandle<Move>::SharedPtr & handle) {
      const std::lock_guard lock(mutex_);
      note("Move to " + pose + (handle ? ": started" : ": refused, the robot is busy"));
      state_.moving = handle != nullptr;
    };
  options.feedback_callback = [this](auto, const std::shared_ptr<const Move::Feedback> feedback) {
      const std::lock_guard lock(mutex_);
      state_.progress = feedback->progress;
    };
  options.result_callback = [this, pose](const rclcpp_action::ClientGoalHandle<Move>::WrappedResult & r) {
      const std::lock_guard lock(mutex_);
      note("Move to " + pose + ": " + (r.result ? r.result->message : "no result"));
      state_.moving = false;
    };
  move_->async_send_goal(goal, options);
}

void RobotLink::cancel_move()
{
  {
    const std::lock_guard lock(mutex_);
    note("Cancelling the move");
    if (!move_->action_server_is_ready()) {          // its server is gone: nothing will ever answer
      state_.moving = false;
      return;
    }
  }
  move_->async_cancel_all_goals();
}

void RobotLink::show_camera(bool on)
{
  if (!on) {
    camera_.reset();                                 // the simulated camera only computes while somebody looks
    const std::lock_guard lock(mutex_);
    state_.camera.release();
    return;
  }
  camera_ = create_subscription<sensor_msgs::msg::Image>("wrist_camera/image", rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & m) {
        try {
          const cv::Mat picture = cv_bridge::toCvCopy(m, "bgr8")->image;
          const std::lock_guard lock(mutex_);
          state_.camera = picture;                   // a new one every time, so the copies in use stay as they are
        } catch (const cv_bridge::Exception & e) {
          RCLCPP_WARN_ONCE(get_logger(), "camera: %s", e.what());
        }
      });
}

}  // namespace robot_dashboard
