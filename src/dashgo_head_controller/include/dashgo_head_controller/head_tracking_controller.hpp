// Project 2: the head tracking loop as a ros2_control controller plugin.
//
// Same maths as Project 1, different home. Instead of a node that sends trajectories to
// another controller, this controller is loaded by the controller_manager and its update()
// is called at the manager's fixed rate (100 Hz here) in the real-time loop:
//
//     read()  -> update() of every active controller -> write()
//
// Rules of update(): no blocking, no memory allocation, no logging at full rate. The reference
// arrives from a non-real-time subscription through a RealtimeThreadSafeBox (try_get never
// blocks), the state goes out through a RealtimePublisher (try_publish never blocks).
//
// Interfaces: command  head_pan_joint/position, head_tilt_joint/position
//             state    head_pan_joint/position, head_tilt_joint/position
// The joints are position-controlled, so a speed u becomes  q_cmd = q + u * period:
// the plant is an integrator, exactly as in Project 1.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "control_msgs/msg/multi_dof_state_stamped.hpp"
#include "controller_interface/controller_interface.hpp"
#include "dashgo_ctrl_lib/pid.hpp"
#include "dashgo_head_controller/head_tracking_controller_parameters.hpp"
#include "dashgo_interfaces/msg/target_estimate.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"

namespace dashgo_head_controller
{

// Plain data: what crosses from the subscription thread to the real-time thread.
struct Reference
{
  bool valid{false};
  double stamp{0.0};       // [s] capture time of the estimate
  double pan{0.0}, pan_rate{0.0}, tilt{0.0}, tilt_rate{0.0};
};

class HeadTrackingController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // for tests: what the subscription would deliver
  void set_reference(const Reference & r) {reference_box_.set(r);}

private:
  void apply_params();

  std::shared_ptr<head_tracking_controller::ParamListener> param_listener_;
  head_tracking_controller::Params params_;

  dashgo_ctrl::Pid pid_[2];
  realtime_tools::RealtimeThreadSafeBox<Reference> reference_box_;
  Reference reference_;     // last reference the RT loop managed to read
  double last_q_[2]{0.0, 0.0};

  rclcpp::Subscription<dashgo_interfaces::msg::TargetEstimate>::SharedPtr reference_sub_;
  using StateMsg = control_msgs::msg::MultiDOFStateStamped;
  rclcpp::Publisher<StateMsg>::SharedPtr state_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<StateMsg>> rt_state_pub_;
  StateMsg state_msg_;      // preallocated in on_configure
};

}  // namespace dashgo_head_controller
