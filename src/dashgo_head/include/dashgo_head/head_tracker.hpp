// Projects 1, 3 and 4: the head tracker as a managed (lifecycle) node.
//
// It reproduces the book's HeadController (law:=book) and replaces it with a proper one
// (law:=pid). The architecture is the book's: detections in, JointTrajectory out to the
// joint_trajectory_controller of the head.
//
// Parameters (all validated, see declare_parameters()):
//   law            book | pid                         (read-only)
//   reference      detection | estimate               (P3: use the Kalman estimate)
//   stamp_mode     latest | stamp                     (P4: camera pose at capture time)
//   rate_hz        control loop rate
//   kp ki kd tf u_max                                 (PID, live-tunable)
//   feedforward    add the estimated target rate (P3)
#pragma once

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "dashgo_ctrl_lib/pid.hpp"
#include "dashgo_head/bearing.hpp"
#include "dashgo_interfaces/msg/loop_timing.hpp"
#include "dashgo_interfaces/msg/target_estimate.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "vision_msgs/msg/detection2_d.hpp"

namespace dashgo_head
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class HeadTracker : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit HeadTracker(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;

  rclcpp::CallbackGroup::SharedPtr control_group() const {return control_group_;}

private:
  void declare_parameters();
  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & params);
  void apply_gains();

  void control_cycle();
  void book_cycle(double pan, double tilt);
  void pid_cycle(double pan, double tilt, double dt);
  bool reference(Bearing & r, Bearing & ff, double & latency);
  void publish_command(double pan_cmd, double tilt_cmd, double v_pan, double v_tilt, double T);
  void publish_timing();

  // configuration
  std::string law_, reference_, stamp_mode_, base_frame_;
  std::vector<std::string> joints_;
  double rate_hz_{10.0}, detection_timeout_{0.5}, book_time_from_start_{0.2};
  bool feedforward_{false};
  Intrinsics k_;
  double width_{640.0}, height_{480.0};

  // controllers
  dashgo_ctrl::Pid pan_pid_, tilt_pid_;
  dashgo_ctrl::BookPid book_pan_{0.0, 1.0, 0.0, 0.3}, book_tilt_{0.0, 1.0, 0.0, 0.3};

  // latest data
  vision_msgs::msg::Detection2D::SharedPtr detection_;
  rclcpp::Time detection_rx_;
  dashgo_interfaces::msg::TargetEstimate::SharedPtr estimate_;
  // /joint_states has several publishers (head broadcaster, wheels): keep the head joints only
  double pan_{0.0}, tilt_{0.0};
  bool have_joints_{false};

  // timing statistics (P4)
  rclcpp::Time last_cycle_;
  std::vector<double> periods_, latencies_;
  rclcpp::Time last_timing_pub_;

  rclcpp::CallbackGroup::SharedPtr control_group_;
  rclcpp::Subscription<vision_msgs::msg::Detection2D>::SharedPtr det_sub_;
  rclcpp::Subscription<dashgo_interfaces::msg::TargetEstimate>::SharedPtr est_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  double base_rate_{0.0};
  rclcpp::Time last_seen_{0, 0, RCL_ROS_TIME};
  double scan_phase_{0.25};   // start the sweep at the centre
  rclcpp_lifecycle::LifecyclePublisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr cmd_pub_;
  rclcpp_lifecycle::LifecyclePublisher<dashgo_interfaces::msg::LoopTiming>::SharedPtr timing_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace dashgo_head
