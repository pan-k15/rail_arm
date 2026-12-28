#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "cvui.h"
#include "robot_link.hpp"

int main(int argc, char ** argv)
{
  using namespace robot_dashboard;
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    View view(load_layout(ament_index_cpp::get_package_share_directory("robot_simulation") + "/config"));
    std::vector<std::string> names;
    {
      rclcpp::Node settings("dashboard_settings");
      names = settings.declare_parameter("robots", std::vector<std::string>{});
    }
    if (names.empty()) {
      names.push_back("");                           // one robot, without a namespace
    }
    std::vector<std::shared_ptr<RobotLink>> links;
    rclcpp::executors::SingleThreadedExecutor executor;
    for (const auto & name : names) {
      links.push_back(std::make_shared<RobotLink>(name));
      executor.add_node(links.back());
    }
    std::thread spinner([&executor] {executor.spin();});
    try {
      cv::namedWindow(WINDOW, cv::WINDOW_AUTOSIZE | cv::WINDOW_GUI_NORMAL);
      cvui::init(WINDOW, 40, false);                 // waits 40 ms per frame: 25 pictures a second
      cv::Mat frame;
      while (rclcpp::ok()) {
        std::vector<Robot> robots;
        for (size_t i = 0; i < links.size(); ++i) {
          robots.push_back({names[i], links[i]->state(), links[i].get()});
        }
        view.draw(frame, robots);
        cvui::imshow(WINDOW, frame);
        if (cv::getWindowProperty(WINDOW, cv::WND_PROP_VISIBLE) < 1) {
          break;                                     // closed
        }
      }
    } catch (const std::exception & e) {
      RCLCPP_FATAL(rclcpp::get_logger("robot_dashboard"), "%s", e.what());
      code = 1;
    }
    rclcpp::shutdown();
    spinner.join();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("robot_dashboard"), "%s", e.what());
    code = 1;
  }
  return code;
}
