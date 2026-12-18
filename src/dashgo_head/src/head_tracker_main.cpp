// Project 4: who runs the control loop?
//
// Like the book's object_tracker_main.cpp, the image processing (here a "vision" node that
// burns vision_load_ms of CPU per frame) and the controller live in one process.
//   executor:=single    one SingleThreadedExecutor for everything (the book's setup):
//                       the control timer waits behind every image callback -> jitter
//   executor:=groups    MultiThreadedExecutor + the controller in its own callback group
//   executor:=separate  one executor per node, each in its own thread (book strategy 2)
#include <chrono>
#include <memory>
#include <thread>

#include "dashgo_head/head_tracker.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection2_d.hpp"

class VisionLoad : public rclcpp::Node
{
public:
  explicit VisionLoad(double load_ms)
  : Node("vision_load"), load_(load_ms)
  {
    sub_ = create_subscription<vision_msgs::msg::Detection2D>(
      "detection", rclcpp::SensorDataQoS(),
      [this](vision_msgs::msg::Detection2D::SharedPtr) {
        // stands for cvtColor + inRange + moments on a 640x480 image
        const auto end = std::chrono::steady_clock::now() +
        std::chrono::duration<double, std::milli>(load_);
        while (std::chrono::steady_clock::now() < end) {}
      });
  }

private:
  double load_;
  rclcpp::Subscription<vision_msgs::msg::Detection2D>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto tracker = std::make_shared<dashgo_head::HeadTracker>();
  const std::string mode = tracker->get_parameter("executor").as_string();
  const double load = tracker->get_parameter("vision_load_ms").as_double();
  auto vision = std::make_shared<VisionLoad>(load);

  if (tracker->get_parameter("autostart").as_bool()) {
    using lifecycle_msgs::msg::State;
    if (tracker->configure().id() != State::PRIMARY_STATE_INACTIVE ||
      tracker->activate().id() != State::PRIMARY_STATE_ACTIVE)
    {
      RCLCPP_ERROR(tracker->get_logger(), "autostart failed");
      rclcpp::shutdown();
      return 1;
    }
  }
  RCLCPP_INFO(tracker->get_logger(), "executor=%s vision_load=%.1f ms", mode.c_str(), load);

  if (mode == "separate") {
    rclcpp::executors::SingleThreadedExecutor ex_ctrl, ex_vision;
    ex_ctrl.add_node(tracker->get_node_base_interface());
    ex_vision.add_node(vision);
    std::thread t([&ex_vision]() {ex_vision.spin();});
    ex_ctrl.spin();
    ex_vision.cancel();
    t.join();
  } else if (mode == "groups") {
    rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
    ex.add_node(tracker->get_node_base_interface());
    ex.add_node(vision);
    ex.spin();
  } else {
    rclcpp::executors::SingleThreadedExecutor ex;
    ex.add_node(tracker->get_node_base_interface());
    ex.add_node(vision);
    ex.spin();
  }
  rclcpp::shutdown();
  return 0;
}
