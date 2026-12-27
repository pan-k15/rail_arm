// Draws the dashboard and turns clicks into commands.
#pragma once

#include <chrono>
#include <string>

#include "robot_dashboard/state.hpp"

namespace robot_dashboard
{

inline const cv::Size WINDOW_SIZE{1200, 800};
inline const std::string WINDOW = "Rail Arm dashboard";

class Commands
{
public:
  virtual ~Commands() = default;
  virtual void estop() = 0;
  virtual void reset_estop() = 0;
  virtual void clear_fault() = 0;
  virtual void home_rail() = 0;
  virtual void send_job(int from, int to, const std::string & item, int count) = 0;
  virtual void cancel_jobs() = 0;
  virtual void move_to(const std::string & pose, double speed) = 0;
  virtual void cancel_move() = 0;
  virtual void show_camera(bool on) = 0;
};

class View
{
public:
  explicit View(Layout layout) : layout_(std::move(layout)) {}

  // One frame. Call cvui::update() or cvui::imshow() after it.
  void draw(cv::Mat & frame, const State & state, Commands & commands);

private:
  void header(cv::Mat & f, const State & s, Commands & c);
  void rail(cv::Mat & f, const State & s);
  void robot(cv::Mat & f, const State & s);
  void jobs(cv::Mat & f, const State & s, Commands & c);
  void moves(cv::Mat & f, const State & s, Commands & c);
  void camera(cv::Mat & f, const State & s, Commands & c);
  void log(cv::Mat & f, const State & s);
  // For what makes the robot move again: the first click asks, a second one within 3 s does it
  bool confirmed(cv::Mat & f, const cv::Rect & r, const std::string & label, bool enabled);

  Layout layout_;
  int from_ = 1, to_ = 3, count_ = 1;
  std::string item_ = "box_medium", asked_;
  std::chrono::steady_clock::time_point asked_at_;
  double speed_ = 50.0;                   // %
  bool camera_on_ = false;
};

}  // namespace robot_dashboard
