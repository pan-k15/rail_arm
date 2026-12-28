// Draws the dashboard and turns clicks into commands.
#pragma once

#include <chrono>
#include <string>

#include "robot_dashboard/state.hpp"

namespace robot_dashboard
{

inline const cv::Size WINDOW_SIZE{1200, 800};
inline constexpr int STRIP_HEIGHT = 52;                  // of the robot tabs, on top of WINDOW_SIZE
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

struct Robot
{
  std::string name;
  State state;
  Commands * commands;
};

class View
{
public:
  explicit View(Layout layout) : layout_(std::move(layout)) {}

  // One frame. Call cvui::update() or cvui::imshow() after it. With several robots there is a tab for each; the panels
  // are for the chosen one, the e-stop is for all.
  void draw(cv::Mat & frame, const std::vector<Robot> & robots);

private:
  void header(cv::Mat & f, const std::vector<Robot> & robots);
  void tabs(cv::Mat & f, const std::vector<Robot> & robots);
  void rail(cv::Mat & f, const State & s);
  void robot(cv::Mat & f, const State & s);
  void jobs(cv::Mat & f, const State & s, Commands & c);
  void moves(cv::Mat & f, const State & s, Commands & c);
  void camera(cv::Mat & f, const State & s, Commands & c);
  void log(cv::Mat & f, const State & s);
  // For what makes the robot move again: the first click asks, a second one within 3 s does it
  bool confirmed(cv::Mat & f, const cv::Rect & r, const std::string & label, bool enabled);

  Layout layout_;
  size_t chosen_ = 0;                     // robot
  int top_ = 0;                           // y offset of the panels
  int from_ = 1, to_ = 3, count_ = 1;
  std::string item_ = "box_medium", asked_;
  std::chrono::steady_clock::time_point asked_at_;
  double speed_ = 50.0;                   // %
  bool camera_on_ = false;
};

}  // namespace robot_dashboard
