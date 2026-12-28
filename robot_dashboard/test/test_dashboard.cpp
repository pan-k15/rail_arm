// Reading the status messages, and real clicks on the buttons. Runs without a screen.
#include <gtest/gtest.h>

#include <cstdlib>

#include <opencv2/imgcodecs.hpp>

#include "cvui.h"
#include "robot_dashboard/view.hpp"

using namespace robot_dashboard;

struct Recorder : Commands
{
  std::vector<std::string> calls;
  void estop() override {calls.push_back("estop");}
  void reset_estop() override {calls.push_back("reset");}
  void clear_fault() override {calls.push_back("clear");}
  void home_rail() override {calls.push_back("home");}
  void send_job(int a, int b, const std::string & item, int n) override
  {
    calls.push_back(cv::format("job %d %d %s %d", a, b, item.c_str(), n));
  }
  void cancel_jobs() override {calls.push_back("cancel jobs");}
  void move_to(const std::string & pose, double speed) override {calls.push_back(cv::format("%s %.2f", pose.c_str(), speed));}
  void cancel_move() override {calls.push_back("cancel move");}
  void show_camera(bool on) override {calls.push_back(on ? "camera on" : "camera off");}
};

class Dashboard : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    cv::namedWindow(WINDOW);
    cvui::init(WINDOW, -1, false);
  }

  void SetUp() override
  {
    state.robot_online = state.jobs_online = state.joints_online = state.vacuum_online = true;
    state.ready = state.homed = true;
    state.speed = 1.0;
    state.homing = "homed";
    state.poses = {"at_station_1", "at_station_2", "home", "stow"};
    mouse(cv::EVENT_MOUSEMOVE, {1, 1});
  }

  std::vector<Robot> robots()
  {
    std::vector<Robot> out{{"arm1", state, &commands}};
    if (two) {
      out.push_back({"arm2", other, &other_commands});
    }
    return out;
  }

  void mouse(int event, cv::Point at)
  {
    cvui::handleMouse(event, at.x, at.y, 0, &cvui::internal::getContext(WINDOW));
    view.draw(frame, robots());
    cvui::update(WINDOW);
  }

  void click(cv::Point at)
  {
    mouse(cv::EVENT_MOUSEMOVE, at);
    mouse(cv::EVENT_LBUTTONDOWN, at);
    mouse(cv::EVENT_LBUTTONUP, at);
  }

  View view{{3.0, 0.25, {{1, 0.375}, {2, 1.125}, {3, 1.875}, {4, 2.625}},
    {{"bottle", {"gripper"}}, {"box_medium", {"vacuum"}}, {"pouch", {"vacuum", "gripper"}}}}};
  State state, other;
  Recorder commands, other_commands;
  bool two = false;
  cv::Mat frame;
  using Calls = std::vector<std::string>;
};

const cv::Point ESTOP{1115, 35}, RESET{830, 35}, CLEAR{965, 35}, FROM_2{468, 267}, TO_4{604, 299}, POUCH{540, 331},
  SEND{540, 396}, CANCEL_JOBS{656, 396}, FIRST_POSE{800, 267}, HOME{1100, 336}, CANCEL_MOVE{1100, 370}, CAMERA{1117, 436};

TEST_F(Dashboard, estop_on_pressing_and_always)
{
  state = State{};                        // offline
  mouse(cv::EVENT_MOUSEMOVE, ESTOP);
  EXPECT_TRUE(commands.calls.empty());
  mouse(cv::EVENT_LBUTTONDOWN, ESTOP);
  EXPECT_EQ(commands.calls, Calls{"estop"});
  mouse(cv::EVENT_LBUTTONUP, ESTOP);
  EXPECT_EQ(commands.calls, Calls{"estop"});
}

TEST_F(Dashboard, sends_the_chosen_job)
{
  click(SEND);
  click(FROM_2);
  click(TO_4);
  click(POUCH);
  click(SEND);
  EXPECT_EQ(commands.calls, (Calls{"job 1 3 box_medium 1", "job 2 4 pouch 1"}));
}

TEST_F(Dashboard, no_job_that_cannot_work)
{
  click({400 + 68 * 2, 267});             // from 3 to 3
  click(SEND);
  click(FROM_2);
  state.estop = true;
  click(SEND);
  state.estop = false;
  state.fault = "dropped";
  click(SEND);
  state.fault = "";
  state.jobs_online = false;
  click(SEND);
  state.jobs_online = true;
  state.tool = "gripper";                 // box_medium is for the vacuum tool
  click(SEND);
  EXPECT_TRUE(commands.calls.empty());
}

TEST_F(Dashboard, what_moves_the_robot_again_asks_twice)
{
  click(RESET);
  click(CLEAR);
  click(HOME);
  EXPECT_TRUE(commands.calls.empty());    // nothing to reset, clear or home
  state.estop = true;
  click(RESET);
  EXPECT_TRUE(commands.calls.empty());
  click(RESET);
  EXPECT_EQ(commands.calls, Calls{"reset"});
  state.estop = false;
  state.fault = "dropped";
  click(CLEAR);
  click(CLEAR);
  state.homed = false;
  click(HOME);
  click(HOME);
  EXPECT_EQ(commands.calls, (Calls{"reset", "clear", "home"}));
}

TEST_F(Dashboard, moves_only_when_ready)
{
  click(CANCEL_MOVE);
  state.ready = false;
  click(FIRST_POSE);
  EXPECT_TRUE(commands.calls.empty());
  state.ready = true;
  click(FIRST_POSE);
  state.moving = true;
  click(FIRST_POSE);
  click(CANCEL_MOVE);
  EXPECT_EQ(commands.calls, (Calls{"at_station_1 0.50", "cancel move"}));
}

TEST_F(Dashboard, cancel_jobs_and_camera)
{
  click(CANCEL_JOBS);
  state.waiting = 1;
  click(CANCEL_JOBS);
  click(CAMERA);
  state.camera = cv::Mat(480, 640, CV_8UC3, cv::Scalar(120, 90, 60));
  click(CAMERA);
  EXPECT_EQ(commands.calls, (Calls{"cancel jobs", "camera on", "camera off"}));
}

TEST_F(Dashboard, two_robots)
{
  const cv::Point tab2{900, 92}, down{0, STRIP_HEIGHT};
  two = true;
  other = state;
  click(ESTOP);
  EXPECT_EQ(commands.calls, Calls{"estop"});
  EXPECT_EQ(other_commands.calls, Calls{"estop"});
  commands.calls.clear();
  other_commands.calls.clear();

  click(SEND + down);
  click(CAMERA + down);
  click(tab2);
  click(SEND + down);
  click(FIRST_POSE + down);
  EXPECT_EQ(commands.calls, (Calls{"job 1 3 box_medium 1", "camera on", "camera off"}));
  EXPECT_EQ(other_commands.calls, (Calls{"camera on", "job 1 3 box_medium 1", "at_station_1 0.50"}));
  commands.calls.clear();
  other_commands.calls.clear();

  state.estop = other.estop = true;       // the second click is on another robot: ask again
  click(RESET);
  click({200, 92});
  click(RESET);
  EXPECT_EQ(commands.calls, Calls{"camera on"});              // the camera follows the tab
  EXPECT_EQ(other_commands.calls, Calls{"camera off"});
  click(RESET);
  EXPECT_EQ(commands.calls, (Calls{"camera on", "reset"}));
  EXPECT_EQ(other_commands.calls, Calls{"camera off"});
}

TEST_F(Dashboard, reads_the_status)
{
  const std::string job = R"({"id":"a","from_station":1,"to_station":3,"item_class":"pouch","count":2,"picked":1)";
  ASSERT_TRUE(read_jobs(R"({"state":"PICKING","fault":"","rail_position":0.1,"homed":true,"tool":"vacuum","speed":1.0,
    "queues":{"1":[],"2":[)" + job + "}]},\"job\":" + job + R"(},"picks":5,"failures":{},"rail_travel":1.0,
    "finished":[)" + job + R"(,"message":"empty"}]})", state));
  EXPECT_EQ(state.job_state, "PICKING");
  EXPECT_TRUE(state.has_job);
  EXPECT_EQ(state.job.to, 3);
  EXPECT_EQ(state.waiting, 1);
  EXPECT_EQ(state.finished.at(0).message, "empty");
  EXPECT_FALSE(read_jobs("{}", state));
  EXPECT_FALSE(read_jobs("nonsense", state));
  EXPECT_EQ(state.picks, 5);
  ASSERT_TRUE(read_safety(R"({"speed":0.25,"reason":"person near","estop":false})", state));
  EXPECT_DOUBLE_EQ(state.speed, 0.25);
  EXPECT_FALSE(read_safety(R"({"speed":0.5})", state));
  EXPECT_EQ(state.speed_reason, "person near");
  view.draw(frame, robots());
  if (const char * path = std::getenv("DASHBOARD_PICTURE")) {
    cv::imwrite(path, frame);
  }
}
