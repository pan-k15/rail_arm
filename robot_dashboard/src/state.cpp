#include "robot_dashboard/state.hpp"

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

namespace robot_dashboard
{

using nlohmann::json;

Layout load_layout(const std::string & config_dir)
{
  Layout out;
  const auto station = YAML::LoadFile(config_dir + "/rail_station.yaml");
  out.rail_length = station["rail"]["length"].as<double>();
  out.home_x = station["rail"]["home_x"].as<double>();
  for (const auto & s : station["stations"]) {
    out.stations[s.first.as<int>()] = s.second["x"].as<double>();
  }
  for (const auto & c : YAML::LoadFile(config_dir + "/items.yaml")["classes"]) {
    out.items[c.first.as<std::string>()] = c.second["tools"].as<std::vector<std::string>>();
  }
  return out;
}

static Job read_job(const json & j)
{
  return {j.at("from_station"), j.at("to_station"), j.at("count"), j.at("picked"), j.at("item_class"),
    j.value("message", "")};
}

bool read_jobs(const std::string & text, State & state)
{
  try {
    const auto j = json::parse(text);
    State s = state;
    s.job_state = j.at("state");
    s.fault = j.at("fault");
    s.tool = j.at("tool");
    s.picks = j.at("picks");
    s.has_job = !j.at("job").is_null();
    s.job = s.has_job ? read_job(j.at("job")) : Job{};
    s.waiting = 0;
    for (const auto & queue : j.at("queues")) {
      s.waiting += static_cast<int>(queue.size());
    }
    s.finished.clear();
    for (const auto & f : j.at("finished")) {
      s.finished.push_back(read_job(f));
    }
    state = std::move(s);
    return true;
  } catch (const json::exception &) {
    return false;
  }
}

bool read_safety(const std::string & text, State & state)
{
  try {
    const auto j = json::parse(text);
    const double speed = j.at("speed");
    const std::string reason = j.at("reason");
    state.estop = j.at("estop");
    state.speed = speed;
    state.speed_reason = reason;
    return true;
  } catch (const json::exception &) {
    return false;
  }
}

}  // namespace robot_dashboard
