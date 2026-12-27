// What the dashboard knows about the robot. No ROS and no drawing in here.
#pragma once

#include <array>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace robot_dashboard
{

struct Layout                             // from rail_station.yaml and items.yaml
{
  double rail_length = 3.0, home_x = 0.0;
  std::map<int, double> stations;         // number, world x
  std::map<std::string, std::vector<std::string>> items;    // class, tools that can pick it
};

Layout load_layout(const std::string & config_dir);

struct Job
{
  int from = 0, to = 0, count = 0, picked = 0;
  std::string item, message;
};

struct State
{
  // From the services and topics; the flags say whether the source is alive
  bool robot_online = false, jobs_online = false, joints_online = false, vacuum_online = false;
  bool ready = false, homed = false, estop = false;
  std::string busy_reason, homing, job_state, fault, speed_reason, tool = "vacuum";
  double speed = 0.0;
  double rail = 0.0;                      // m
  std::array<double, 6> joints{};         // rad
  cv::Point3d tcp;                        // m
  double pressure = 0.0;                  // kPa
  bool gripped = false;
  std::vector<std::string> poses;
  bool has_job = false;
  Job job;
  int waiting = 0, picks = 0;
  std::vector<Job> finished;              // oldest first
  bool moving = false;                    // a movement from this dashboard
  double progress = 0.0;
  cv::Mat camera;                         // empty: no picture
  std::deque<std::string> log;
  std::string alarm;                      // an e-stop that was not confirmed
};

// Read the JSON of /rail/status and /safety/state. False and unchanged if it is not valid.
bool read_jobs(const std::string & json, State & state);
bool read_safety(const std::string & json, State & state);

}  // namespace robot_dashboard
