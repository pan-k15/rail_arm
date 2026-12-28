#include "robot_dashboard/view.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "cvui.h"

namespace robot_dashboard
{

namespace
{
constexpr unsigned WHITE = 0xe6e6e6, GREY = 0x9a9a9a, DIM = 0x6a6a6a, GREEN = 0x35a853, AMBER = 0xd98a00, RED = 0xc62828,
  BLUE = 0x2f6fb5, BUTTON = 0x4a4f55, PANEL = 0x2b2e31, BORDER = 0x4a4d50;

void text(cv::Mat & f, int x, int y, const std::string & s, unsigned color = WHITE, double size = 0.42)
{
  cvui::text(f, x, y, s, size, color);
}

// The font is about 7.2 px wide per character at size 0.42
std::string cut(const std::string & s, size_t length)
{
  return s.size() <= length ? s : s.substr(0, length - 2) + "..";
}

bool button(cv::Mat & f, const cv::Rect & r, const std::string & label, bool enabled = true, unsigned color = BUTTON)
{
  if (!enabled) {
    int baseline = 0;
    const auto size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.42, 1, &baseline);
    cvui::rect(f, r.x, r.y, r.width, r.height, BORDER, PANEL);
    text(f, r.x + (r.width - size.width) / 2, r.y + (r.height - size.height) / 2, label, DIM);
    return false;
  }
  return cvui::button(f, r.x, r.y, r.width, r.height, label, 0.42, color);
}

void panel(cv::Mat & f, const cv::Rect & r, const std::string & title)
{
  cvui::rect(f, r.x, r.y, r.width, r.height, BORDER, PANEL);
  text(f, r.x + 12, r.y + 10, title, GREY, 0.45);
}

void bar(cv::Mat & f, const cv::Rect & r, double share, unsigned color)
{
  cvui::rect(f, r.x, r.y, r.width, r.height, BORDER, 0x1e2022);
  const int w = static_cast<int>(std::clamp(share, 0.0, 1.0) * (r.width - 2));
  if (w > 0) {
    cvui::rect(f, r.x + 1, r.y + 1, w, r.height - 2, color, color);
  }
}

std::string describe(const Job & j)
{
  return cv::format("%s  %d -> %d   %d of %d", j.item.c_str(), j.from, j.to, j.picked, j.count);
}

struct Status
{
  unsigned color;
  std::string what, why;
};

Status status(const State & s)
{
  if (!s.alarm.empty()) {
    return {RED, "E-STOP NOT CONFIRMED", s.alarm};
  }
  if (s.estop) {
    return {RED, "E-STOP", "The robot is stopped. Look first, then reset."};
  }
  if (!s.robot_online) {
    return {DIM, "OFFLINE", "No answer from the robot. Is the bringup running?"};
  }
  if (!s.fault.empty()) {
    return {RED, "FAULT", s.fault};
  }
  if (s.speed < 0.999) {
    return {AMBER, s.speed > 0.0 ? "SLOW" : "PAUSED", s.speed_reason};
  }
  if (!s.ready) {
    return {BLUE, "BUSY", s.busy_reason};
  }
  return {GREEN, "READY", s.jobs_online ? "" : "No job server: only single moves"};
}
}  // namespace

void View::draw(cv::Mat & frame, const std::vector<Robot> & robots)
{
  top_ = robots.size() > 1 ? STRIP_HEIGHT : 0;
  frame.create(WINDOW_SIZE + cv::Size(0, top_), CV_8UC3);
  frame = cv::Scalar(29, 26, 24);
  if (robots.empty()) {
    return;
  }
  chosen_ = std::min(chosen_, robots.size() - 1);
  if (robots.size() > 1) {
    tabs(frame, robots);
  }
  header(frame, robots);
  const State & state = robots[chosen_].state;
  Commands & commands = *robots[chosen_].commands;
  rail(frame, state);
  robot(frame, state);
  jobs(frame, state, commands);
  moves(frame, state, commands);
  camera(frame, state, commands);
  log(frame, state);
}

void View::tabs(cv::Mat & f, const std::vector<Robot> & robots)
{
  const int width = (1180 - 10 * (static_cast<int>(robots.size()) - 1)) / static_cast<int>(robots.size());
  for (size_t i = 0; i < robots.size(); ++i) {
    const auto & s = robots[i].state;
    const cv::Rect r(10 + static_cast<int>(i) * (width + 10), 70, width, 44);
    if (cvui::iarea(r.x, r.y, r.width, r.height) == cvui::CLICK && i != chosen_) {
      if (camera_on_) {                   // only the camera that is looked at computes
        robots[chosen_].commands->show_camera(false);
        robots[i].commands->show_camera(true);
      }
      asked_.clear();                     // a question was about the other robot
      chosen_ = i;
    }
    const auto now = status(s);
    cvui::rect(f, r.x, r.y, r.width, r.height, i == chosen_ ? 0xffffff : BORDER, i == chosen_ ? 0x3a3f44 : PANEL);
    cvui::rect(f, r.x + 1, r.y + 1, 8, r.height - 2, now.color, now.color);
    text(f, r.x + 20, r.y + 7, robots[i].name, i == chosen_ ? WHITE : GREY, 0.5);
    text(f, r.x + 110, r.y + 8, now.what);
    text(f, r.x + 20, r.y + 27, cut(s.has_job ? describe(s.job) + "   " + s.job_state : now.why,
      static_cast<size_t>(width / 7.6) - 4), GREY, 0.38);
  }
}

bool View::confirmed(cv::Mat & f, const cv::Rect & r, const std::string & label, bool enabled)
{
  const auto now = std::chrono::steady_clock::now();
  const bool asking = enabled && asked_ == label && now - asked_at_ < std::chrono::seconds(3);
  if (!button(f, r, asking ? "Sure? Click again" : label, enabled, asking ? AMBER : BUTTON)) {
    return false;
  }
  asked_ = asking ? "" : label;
  asked_at_ = now;
  return asking;
}

void View::header(cv::Mat & f, const std::vector<Robot> & robots)
{
  const State & s = robots[chosen_].state;
  Commands & c = *robots[chosen_].commands;
  text(f, 16, 18, robots.size() > 1 ? robots[chosen_].name : "RAIL ARM", WHITE, 0.8);
  const auto now = status(s);
  cvui::rect(f, 170, 14, 230, 42, now.color, now.color);
  text(f, 182, 28, now.what, 0xffffff, 0.5);
  text(f, 415, 28, cut(now.why, 47));

  if (confirmed(f, {770, 14, 125, 42}, "Reset e-stop", s.estop)) {
    c.reset_estop();
  }
  if (confirmed(f, {903, 14, 125, 42}, "Clear fault", !s.fault.empty() && !s.estop)) {
    c.clear_fault();
  }
  // Always active, for all robots, and on pressing, not on letting go
  const cv::Rect stop(1040, 8, 150, 54);
  const int mouse = cvui::iarea(stop.x, stop.y, stop.width, stop.height);
  cvui::rect(f, stop.x, stop.y, stop.width, stop.height, 0xffffff, mouse == cvui::OUT ? RED : 0xe53935);
  const bool several = robots.size() > 1;
  text(f, stop.x + (several ? 14 : 34), stop.y + 19, several ? "E-STOP ALL" : "E-STOP", 0xffffff, several ? 0.6 : 0.65);
  if (mouse == cvui::DOWN) {
    for (const auto & robot : robots) {
      robot.commands->estop();
    }
  }
}

void View::rail(cv::Mat & f, const State & s)
{
  const cv::Rect r(10, top_ + 72, 1180, 138);
  panel(f, r, "Rail");
  const double scale = (r.width - 80) / layout_.rail_length;
  const auto px = [&](double x) {return r.x + 40 + static_cast<int>(x * scale);};
  for (const auto & [number, x] : layout_.stations) {
    const bool from = s.has_job && s.job.from == number, to = s.has_job && s.job.to == number;
    cvui::rect(f, px(x) - 70, r.y + 34, 140, 36, from || to ? 0xffffff : BORDER, from ? BLUE : to ? GREEN : 0x3b5568);
    text(f, px(x) - 60, r.y + 47, cv::format("Station %d%s", number, from ? " from" : to ? " to" : ""));
  }
  cvui::rect(f, px(0), r.y + 98, px(layout_.rail_length) - px(0), 8, BORDER, 0x70757a);
  if (s.joints_online) {
    const int x = px(layout_.home_x + s.rail);
    cvui::rect(f, x - 30, r.y + 86, 60, 32, 0xffffff, s.homed ? 0xd9601a : DIM);
    const cv::Point tool(px(s.tcp.x), r.y + 98 - static_cast<int>(s.tcp.y * 100));
    if (s.robot_online) {
      cv::line(f, {x, r.y + 98}, tool, {200, 200, 200}, 2, cv::LINE_AA);
      cv::circle(f, tool, 6, s.gripped ? cv::Scalar(83, 168, 53) : cv::Scalar(230, 230, 230), cv::FILLED, cv::LINE_AA);
    }
  }
}

void View::robot(cv::Mat & f, const State & s)
{
  const cv::Rect r(10, top_ + 220, 280, 370);
  panel(f, r, "Robot");
  int y = r.y + 38;
  const auto row = [&](const std::string & name, const std::string & value, unsigned color = WHITE) {
      text(f, r.x + 12, y, name, GREY);
      text(f, r.x + 95, y, cut(value, 25), color);
      y += 24;
    };
  const std::string none = "no data";
  row("Homing", s.homing.empty() ? none : cut(s.homing, 23), s.homed ? WHITE : AMBER);
  row("Rail", s.joints_online ? cv::format("%.3f m", s.rail) : none);
  row("Tool", s.robot_online ? cv::format("%.2f  %.2f  %.2f m", s.tcp.x, s.tcp.y, s.tcp.z) : none);
  row("Vacuum", s.vacuum_online ? cv::format("%.0f kPa%s", s.pressure, s.gripped ? "  holding" : "") : none,
    s.gripped ? GREEN : WHITE);
  row("Speed", s.robot_online ? cv::format("%.0f %%", 100 * s.speed) : none, s.speed < 0.999 ? AMBER : WHITE);
  y += 8;
  for (size_t i = 0; i < s.joints.size(); ++i) {
    const double q = s.joints[i];
    text(f, r.x + 12, y, cv::format("Joint %d", static_cast<int>(i) + 1), GREY);
    const cv::Rect track(r.x + 95, y + 2, 105, 8);
    cvui::rect(f, track.x, track.y, track.width, track.height, BORDER, 0x1e2022);
    if (s.joints_online) {
      const int half = track.width / 2, w = static_cast<int>(std::clamp(q / CV_PI, -1.0, 1.0) * half);
      cvui::rect(f, track.x + half + std::min(w, 0), track.y + 1, std::max(std::abs(w), 1), track.height - 2, BLUE, BLUE);
      text(f, r.x + 208, y, cv::format("%.0f deg", q * 180 / CV_PI));
    }
    y += 24;
  }
  text(f, r.x + 12, r.y + r.height - 24, "Items moved since start", GREY);
  text(f, r.x + 208, r.y + r.height - 24, s.jobs_online ? std::to_string(s.picks) : "-");
}

void View::jobs(cv::Mat & f, const State & s, Commands & c)
{
  const cv::Rect r(300, top_ + 220, 430, 370);
  panel(f, r, "Pick job");
  const auto stations = [&](int y, const std::string & name, int & chosen) {
      text(f, r.x + 12, y + 8, name, GREY);
      int x = r.x + 70;
      for (const auto & station : layout_.stations) {
        if (button(f, {x, y, 60, 26}, std::to_string(station.first), true, chosen == station.first ? BLUE : BUTTON)) {
          chosen = station.first;
        }
        x += 68;
      }
    };
  stations(r.y + 34, "From", from_);
  stations(r.y + 66, "To", to_);
  text(f, r.x + 12, r.y + 106, "Item", GREY);
  int i = 0;
  bool item_ok = false;
  for (const auto & [name, tools] : layout_.items) {
    if (std::find(tools.begin(), tools.end(), s.tool) == tools.end()) {
      continue;                           // not for this tool
    }
    item_ok |= name == item_;
    if (button(f, {r.x + 70 + i % 3 * 116, r.y + 98 + i / 3 * 32, 108, 26}, name, true, name == item_ ? BLUE : BUTTON)) {
      item_ = name;
    }
    ++i;
  }
  text(f, r.x + 12, r.y + 170, "Count", GREY);
  cvui::counter(f, r.x + 70, r.y + 164, &count_);
  count_ = std::clamp(count_, 1, 20);
  const bool possible = s.jobs_online && s.fault.empty() && !s.estop && from_ != to_ && item_ok;
  if (button(f, {r.x + 186, r.y + 162, 108, 28}, "Send job", possible, GREEN)) {
    c.send_job(from_, to_, item_, count_);
  }
  if (button(f, {r.x + 302, r.y + 162, 108, 28}, "Cancel all jobs", s.jobs_online && (s.has_job || s.waiting))) {
    c.cancel_jobs();
  }
  if (from_ == to_) {
    text(f, r.x + 70, r.y + 199, "From and to are the same station", AMBER);
  }

  int y = r.y + 222;
  text(f, r.x + 12, y, "Now", GREY);
  text(f, r.x + 70, y, !s.jobs_online ? "no job server" : s.has_job ? cut(describe(s.job), 48) : "nothing");
  y += 22;
  if (s.jobs_online) {
    text(f, r.x + 70, y, cut(s.job_state, 24), s.job_state == "IDLE" ? GREY : BLUE + 0x303030);
    text(f, r.x + 270, y, cv::format("%d waiting", s.waiting), GREY);
  }
  y += 28;
  text(f, r.x + 12, y, "Done", GREY);
  for (size_t k = 0; k < std::min<size_t>(4, s.finished.size()); ++k) {
    const auto & j = s.finished[s.finished.size() - 1 - k];
    text(f, r.x + 70, y, cut(describe(j), 48), j.picked == j.count ? GREEN : AMBER);
    y += 22;
  }
}

void View::moves(cv::Mat & f, const State & s, Commands & c)
{
  const cv::Rect r(740, top_ + 220, 450, 190);
  panel(f, r, "Move to");
  const bool possible = s.robot_online && s.ready && !s.estop && !s.moving;
  int i = 0;
  for (const auto & pose : s.poses) {
    if (i == 8) {
      break;
    }
    if (button(f, {r.x + 12 + i % 4 * 108, r.y + 34 + i / 4 * 32, 102, 26}, pose, possible)) {
      c.move_to(pose, speed_ / 100);
    }
    ++i;
  }
  if (s.poses.empty()) {
    text(f, r.x + 12, r.y + 42, "The poses appear when the robot is online", DIM);
  }
  text(f, r.x + 12, r.y + 124, "Speed %", GREY);
  cvui::trackbar(f, r.x + 66, r.y + 102, 200, &speed_, 10.0, 100.0, 1, "%.0Lf", cvui::TRACKBAR_DISCRETE, 5.0);
  if (confirmed(f, {r.x + 280, r.y + 102, 158, 28}, "Home rail", s.robot_online && !s.homed && !s.estop)) {
    c.home_rail();
  }
  if (button(f, {r.x + 280, r.y + 136, 158, 28}, "Cancel move", s.moving, AMBER)) {
    c.cancel_move();
  }
  if (s.moving) {
    bar(f, {r.x + 12, r.y + 172, 426, 8}, s.progress, BLUE);
  }
}

void View::camera(cv::Mat & f, const State & s, Commands & c)
{
  const cv::Rect r(740, top_ + 420, 450, 370);
  panel(f, r, "Wrist camera");
  const bool before = camera_on_;
  cvui::checkbox(f, r.x + 370, r.y + 9, "Show", &camera_on_);
  if (camera_on_ != before) {
    c.show_camera(camera_on_);
  }
  const cv::Rect area(r.x + 10, r.y + 32, r.width - 20, r.height - 42);
  if (camera_on_ && !s.camera.empty()) {
    const double scale = std::min(area.width / double(s.camera.cols), area.height / double(s.camera.rows));
    cv::Mat small;
    cv::resize(s.camera, small, {}, scale, scale, cv::INTER_AREA);
    const cv::Rect inside(0, 0, std::min(small.cols, area.width), std::min(small.rows, area.height));
    small(inside).copyTo(f(cv::Rect(area.x + (area.width - inside.width) / 2, area.y, inside.width, inside.height)));
  } else {
    cvui::rect(f, area.x, area.y, area.width, area.height, BORDER, 0x1e2022);
    text(f, area.x + 130, area.y + area.height / 2, camera_on_ ? "waiting for a picture" : "off, to save computing time", DIM);
  }
}

void View::log(cv::Mat & f, const State & s)
{
  const cv::Rect r(10, top_ + 600, 720, 190);
  panel(f, r, "Messages");
  const size_t lines = 7, first = s.log.size() > lines ? s.log.size() - lines : 0;
  for (size_t i = first; i < s.log.size(); ++i) {
    text(f, r.x + 12, r.y + 34 + static_cast<int>(i - first) * 21, cut(s.log[i], 94));
  }
}

}  // namespace robot_dashboard
