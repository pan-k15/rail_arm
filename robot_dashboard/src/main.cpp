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
    const auto link = std::make_shared<RobotLink>();
    std::thread spinner([&link] {rclcpp::spin(link);});
    try {
      cv::namedWindow(WINDOW, cv::WINDOW_AUTOSIZE | cv::WINDOW_GUI_NORMAL);
      cvui::init(WINDOW, 40, false);                 // waits 40 ms per frame: 25 pictures a second
      cv::Mat frame;
      while (rclcpp::ok()) {
        view.draw(frame, link->state(), *link);
        cvui::imshow(WINDOW, frame);
        if (cv::getWindowProperty(WINDOW, cv::WND_PROP_VISIBLE) < 1) {
          break;                                     // closed
        }
      }
    } catch (const std::exception & e) {
      RCLCPP_FATAL(link->get_logger(), "%s", e.what());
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
