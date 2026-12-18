#include "dashgo_head_controller/head_tracking_controller.hpp"

#include <algorithm>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"

namespace dashgo_head_controller
{

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

CallbackReturn HeadTrackingController::on_init()
{
  try {
    param_listener_ = std::make_shared<head_tracking_controller::ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "parameters: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration HeadTrackingController::command_interface_configuration() const
{
  InterfaceConfiguration c;
  c.type = interface_configuration_type::INDIVIDUAL;
  for (const auto & j : params_.joints) {
    c.names.push_back(j + "/position");
  }
  return c;
}

InterfaceConfiguration HeadTrackingController::state_interface_configuration() const
{
  InterfaceConfiguration c;
  c.type = interface_configuration_type::INDIVIDUAL;
  for (const auto & j : params_.joints) {
    c.names.push_back(j + "/position");
  }
  return c;
}

void HeadTrackingController::apply_params()
{
  dashgo_ctrl::PidGains g;
  g.kp = params_.kp;
  g.ki = params_.ki;
  g.kd = params_.kd;
  g.tf = params_.tf;
  g.u_max = params_.u_max;
  g.u_min = -params_.u_max;
  pid_[0].set_gains(g);
  pid_[1].set_gains(g);
}

CallbackReturn HeadTrackingController::on_configure(const rclcpp_lifecycle::State &)
{
  params_ = param_listener_->get_params();
  apply_params();

  // non-real-time side: the subscription callback runs in the manager's executor
  reference_sub_ = get_node()->create_subscription<dashgo_interfaces::msg::TargetEstimate>(
    "~/reference", rclcpp::SystemDefaultsQoS(),
    [this](const dashgo_interfaces::msg::TargetEstimate::SharedPtr m) {
      Reference r;
      r.valid = m->valid;
      r.stamp = rclcpp::Time(m->header.stamp).seconds();
      r.pan = m->pan;
      r.pan_rate = m->pan_rate;
      r.tilt = m->tilt;
      r.tilt_rate = m->tilt_rate;
      reference_box_.set(r);   // may block briefly: fine, this is not the RT thread
    });

  state_pub_ = get_node()->create_publisher<StateMsg>("~/controller_state", rclcpp::SystemDefaultsQoS());
  rt_state_pub_ = std::make_unique<realtime_tools::RealtimePublisher<StateMsg>>(state_pub_);
  state_msg_.dof_states.resize(2);   // allocate once, here, never in update()
  for (size_t i = 0; i < 2; ++i) {
    state_msg_.dof_states[i].name = params_.joints[i];
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn HeadTrackingController::on_activate(const rclcpp_lifecycle::State &)
{
  for (size_t i = 0; i < 2; ++i) {
    last_q_[i] = state_interfaces_[i].get_optional().value_or(0.0);
    pid_[i].reset();
  }
  reference_ = Reference{};
  reference_box_.set(Reference{});
  return CallbackReturn::SUCCESS;
}

CallbackReturn HeadTrackingController::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (size_t i = 0; i < 2; ++i) {   // leave the joints where they are
    (void)command_interfaces_[i].set_value(last_q_[i]);
  }
  return CallbackReturn::SUCCESS;
}

return_type HeadTrackingController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (param_listener_->is_old(params_)) {   // live tuning with `ros2 param set`
    params_ = param_listener_->get_params();
    apply_params();
  }
  const double dt = period.seconds();

  // 1. read the state (a failed read keeps the last value: never block)
  double q[2];
  for (size_t i = 0; i < 2; ++i) {
    q[i] = state_interfaces_[i].get_optional().value_or(last_q_[i]);
    last_q_[i] = q[i];
  }

  // 2. take the newest reference if the box is free this cycle
  if (const auto r = reference_box_.try_get()) {
    reference_ = *r;
  }
  const double age = time.seconds() - reference_.stamp;
  const bool fresh = reference_.valid && age >= -0.05 && age < params_.reference_timeout;

  double r[2] = {q[0], q[1]}, ff[2] = {0.0, 0.0}, u[2] = {0.0, 0.0};
  if (fresh) {
    // TODO(student) [P2]: write this part, the tests tell you what it must do
    (void)dt;
  } else {
    pid_[0].reset();
    pid_[1].reset();
  }

  // 4. write: position interfaces integrate the speed
  for (size_t i = 0; i < 2; ++i) {
    const double cmd = std::clamp(q[i] + u[i] * dt, params_.lower_limits[i], params_.upper_limits[i]);
    if (!command_interfaces_[i].set_value(cmd)) {
      return return_type::OK;   // interface busy this cycle: skip, do not wait
    }
  }

  // 5. publish the state without blocking (a missed message is fine)
  for (size_t i = 0; i < 2; ++i) {
    auto & s = state_msg_.dof_states[i];
    s.reference = r[i];
    s.feedback = q[i];
    s.error = r[i] - q[i];
    s.time_step = dt;
    s.output = u[i];
  }
  state_msg_.header.stamp = time;
  (void)rt_state_pub_->try_publish(state_msg_);
  return return_type::OK;
}

}  // namespace dashgo_head_controller

PLUGINLIB_EXPORT_CLASS(
  dashgo_head_controller::HeadTrackingController, controller_interface::ControllerInterface)
