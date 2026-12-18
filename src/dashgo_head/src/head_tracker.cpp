#include "dashgo_head/head_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>

#include "tf2/exceptions.h"

namespace dashgo_head
{

using std::placeholders::_1;
using rcl_interfaces::msg::FloatingPointRange;
using rcl_interfaces::msg::ParameterDescriptor;

static ParameterDescriptor range(const std::string & text, double lo, double hi, bool ro = false)
{
  ParameterDescriptor d;
  d.description = text;
  d.read_only = ro;
  FloatingPointRange r;
  r.from_value = lo;
  r.to_value = hi;
  d.floating_point_range.push_back(r);
  return d;
}

static ParameterDescriptor text(const std::string & t, bool ro = true)
{
  ParameterDescriptor d;
  d.description = t;
  d.read_only = ro;
  return d;
}

HeadTracker::HeadTracker(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("head_tracker", options)
{
  declare_parameters();
}

void HeadTracker::declare_parameters()
{
  declare_parameter("law", "pid", text("book: the book's PIDController; pid: dashgo_ctrl::Pid"));
  declare_parameter("reference", "detection", text("detection | estimate (Kalman, P3)"));
  declare_parameter(
    "stamp_mode", "stamp",
    text("latest | stamp | fixed_frame: camera pose used for a pixel (P4)", false));
  declare_parameter("fixed_frame", "odom", text("world-fixed frame for stamp_mode fixed_frame"));
  declare_parameter("base_feedforward", false, text("cancel the base yaw rate on the pan joint (P4)", false));
  declare_parameter("rate_hz", 50.0, range("control loop rate [Hz]", 1.0, 500.0, true));
  declare_parameter("kp", 4.0, range("proportional gain [1/s]", 0.0, 100.0));
  declare_parameter("ki", 2.0, range("integral gain [1/s^2]", 0.0, 100.0));
  declare_parameter("kd", 0.0, range("derivative gain [-]", 0.0, 10.0));
  declare_parameter("tf", 0.05, range("derivative filter time constant [s]", 0.0, 1.0));
  declare_parameter("u_max", 2.5, range("head speed limit [rad/s]", 0.0, 3.0));
  declare_parameter("feedforward", false, text("add the estimated target rate (P3)", false));
  declare_parameter("detection_timeout", 0.5, range("hold when data is older [s]", 0.05, 5.0));
  declare_parameter("book_time_from_start", 0.2, range("book: trajectory duration [s]", 0.01, 2.0));
  declare_parameter("fx", 554.26, range("focal length x [px]", 1.0, 5000.0, true));
  declare_parameter("fy", 554.26, range("focal length y [px]", 1.0, 5000.0, true));
  declare_parameter("width", 640.0, range("image width [px]", 1.0, 10000.0, true));
  declare_parameter("height", 480.0, range("image height [px]", 1.0, 10000.0, true));
  declare_parameter("base_frame", "head_base", text("frame the bearing is expressed in"));
  declare_parameter(
    "joints", std::vector<std::string>{"head_pan_joint", "head_tilt_joint"}, text("pan, tilt"));
  declare_parameter("executor", "single", text("single | groups | separate (P4, read by main)"));
  declare_parameter("vision_load_ms", 0.0, range("simulated image processing per frame [ms]", 0.0, 200.0, true));
  declare_parameter("autostart", true, text("configure and activate on start"));
  // capstone: search with the head when nothing has been seen for lost_timeout
  declare_parameter("scan_when_lost", false, text("sweep pan to search (P8)", false));
  declare_parameter("lost_timeout", 1.0, range("hold this long before scanning [s]", 0.0, 10.0));
  declare_parameter("scan_amplitude", 1.2, range("pan sweep amplitude [rad]", 0.0, 2.0));
  declare_parameter("scan_rate", 0.8, range("pan sweep speed [rad/s]", 0.05, 3.0));
  declare_parameter("scan_tilt", 0.15, range("tilt while scanning, down positive [rad]", -0.8, 0.8));
}

rcl_interfaces::msg::SetParametersResult HeadTracker::on_parameters(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  for (const auto & p : params) {
    if (p.get_name() == "reference" &&
      p.as_string() != "detection" && p.as_string() != "estimate")
    {
      res.successful = false;
      res.reason = "reference must be detection or estimate";
    }
    if (p.get_name() == "stamp_mode" && p.as_string() != "latest" && p.as_string() != "stamp" &&
      p.as_string() != "fixed_frame")
    {
      res.successful = false;
      res.reason = "stamp_mode must be latest, stamp or fixed_frame";
    }
  }
  return res;
}

void HeadTracker::apply_gains()
{
  dashgo_ctrl::PidGains g;
  g.kp = get_parameter("kp").as_double();
  g.ki = get_parameter("ki").as_double();
  g.kd = get_parameter("kd").as_double();
  g.tf = get_parameter("tf").as_double();
  g.u_max = get_parameter("u_max").as_double();
  g.u_min = -g.u_max;
  pan_pid_.set_gains(g);   // gains change, the integral stays: bumpless
  tilt_pid_.set_gains(g);
  feedforward_ = get_parameter("feedforward").as_bool();
  reference_ = get_parameter("reference").as_string();
  stamp_mode_ = get_parameter("stamp_mode").as_string();
  detection_timeout_ = get_parameter("detection_timeout").as_double();
  book_time_from_start_ = get_parameter("book_time_from_start").as_double();
}

CallbackReturn HeadTracker::on_configure(const rclcpp_lifecycle::State &)
{
  law_ = get_parameter("law").as_string();
  if (law_ != "book" && law_ != "pid") {
    RCLCPP_ERROR(get_logger(), "law must be 'book' or 'pid', got '%s'", law_.c_str());
    return CallbackReturn::FAILURE;
  }
  joints_ = get_parameter("joints").as_string_array();
  if (joints_.size() != 2) {
    RCLCPP_ERROR(get_logger(), "joints must list exactly [pan, tilt]");
    return CallbackReturn::FAILURE;
  }
  rate_hz_ = get_parameter("rate_hz").as_double();
  k_.fx = get_parameter("fx").as_double();
  k_.fy = get_parameter("fy").as_double();
  width_ = get_parameter("width").as_double();
  height_ = get_parameter("height").as_double();
  k_.cx = width_ / 2.0;
  k_.cy = height_ / 2.0;
  base_frame_ = get_parameter("base_frame").as_string();
  apply_gains();
  // the book's gains, set in its on_configure
  book_pan_.set_pid(0.4, 0.05, 0.55);
  book_tilt_.set_pid(0.4, 0.05, 0.55);

  param_cb_ = add_on_set_parameters_callback(std::bind(&HeadTracker::on_parameters, this, _1));

  control_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = control_group_;

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  det_sub_ = create_subscription<vision_msgs::msg::Detection2D>(
    "detection", rclcpp::SensorDataQoS(),
    [this](vision_msgs::msg::Detection2D::SharedPtr m) {
      detection_ = m;
      detection_rx_ = now();
    }, opts);
  est_sub_ = create_subscription<dashgo_interfaces::msg::TargetEstimate>(
    "target_estimate", 10,
    [this](dashgo_interfaces::msg::TargetEstimate::SharedPtr m) {estimate_ = m;}, opts);
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "odom", 10, [this](nav_msgs::msg::Odometry::SharedPtr m) {base_rate_ = m->twist.twist.angular.z;},
    opts);
  js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::JointState::SharedPtr m) {
      // several nodes publish /joint_states and the order is not guaranteed: match names
      for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
        if (m->name[i] == joints_[0]) {pan_ = m->position[i]; have_joints_ = true;}
        if (m->name[i] == joints_[1]) {tilt_ = m->position[i];}
      }
    }, opts);
  cmd_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("joint_command", 10);
  timing_pub_ = create_publisher<dashgo_interfaces::msg::LoopTiming>("~/timing", 10);
  RCLCPP_INFO(get_logger(), "configured: law=%s rate=%.0f Hz", law_.c_str(), rate_hz_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn HeadTracker::on_activate(const rclcpp_lifecycle::State &)
{
  cmd_pub_->on_activate();
  timing_pub_->on_activate();
  pan_pid_.reset();
  tilt_pid_.reset();
  last_cycle_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_timing_pub_ = now();
  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / rate_hz_),
    std::bind(&HeadTracker::control_cycle, this), control_group_);
  RCLCPP_INFO(get_logger(), "active");
  return CallbackReturn::SUCCESS;
}

CallbackReturn HeadTracker::on_deactivate(const rclcpp_lifecycle::State &)
{
  timer_.reset();
  if (have_joints_) {  // stop where we are: hold the current position
    publish_command(pan_, tilt_, 0.0, 0.0, 0.5);
  }
  cmd_pub_->on_deactivate();
  timing_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

CallbackReturn HeadTracker::on_cleanup(const rclcpp_lifecycle::State &)
{
  det_sub_.reset();
  odom_sub_.reset();
  est_sub_.reset();
  js_sub_.reset();
  cmd_pub_.reset();
  timing_pub_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  remove_on_set_parameters_callback(param_cb_.get());
  param_cb_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn HeadTracker::on_shutdown(const rclcpp_lifecycle::State &)
{
  timer_.reset();
  return CallbackReturn::SUCCESS;
}

void HeadTracker::control_cycle()
{
  const rclcpp::Time t = now();
  double dt = 1.0 / rate_hz_;
  if (last_cycle_.nanoseconds() > 0) {
    dt = (t - last_cycle_).seconds();   // measured, not assumed
    periods_.push_back(dt);
  }
  last_cycle_ = t;
  apply_gains();

  if (!have_joints_) {
    return;
  }
  const double pan = pan_, tilt = tilt_;
  if (law_ == "book") {
    book_cycle(pan, tilt);
  } else {
    pid_cycle(pan, tilt, dt);
  }
  publish_timing();
}

// The book's control_sycle(): output = position increment, 200 ms trajectories,
// recentre when no detection arrived in the last 100 ms (here: detection_timeout).
void HeadTracker::book_cycle(double pan, double tilt)
{
  if (!detection_ || (now() - detection_rx_).seconds() > detection_timeout_) {
    publish_command(0.0, 0.0, 0.0, 0.0, 1.0);
    return;
  }
  const double e_pan = book_normalised(detection_->bbox.center.position.x, width_);
  const double e_tilt = book_normalised(detection_->bbox.center.position.y, height_);
  const double c_pan = book_pan_.get_output(e_pan);
  const double c_tilt = book_tilt_.get_output(e_tilt);
  // book: positions = feedback - control (tilt sign as in the book, for TIAGo's head)
  publish_command(pan - c_pan, tilt + c_tilt, 0.0, 0.0, book_time_from_start_);
  latencies_.push_back((now() - rclcpp::Time(detection_->header.stamp)).seconds());
}

bool HeadTracker::reference(Bearing & r, Bearing & ff, double & latency)
{
  ff = {0.0, 0.0};
  if (reference_ == "estimate") {
    if (!estimate_ || !estimate_->valid) {return false;}
    const double age = (now() - rclcpp::Time(estimate_->header.stamp)).seconds();
    if (age > detection_timeout_) {return false;}
    // TODO(student) [P3/P4]: write this part, the tests tell you what it must do
    r.pan = estimate_->pan; r.tilt = estimate_->tilt;
    latency = age;
    return true;
  }
  if (!detection_) {return false;}
  const rclcpp::Time stamp(detection_->header.stamp);
  latency = (now() - stamp).seconds();
  if (latency > detection_timeout_) {return false;}
  geometry_msgs::msg::TransformStamped tf;
  try {
    // TODO(student) [P3/P4]: write this part, the tests tell you what it must do
    tf = tf_buffer_->lookupTransform(base_frame_, detection_->header.frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", ex.what());
    return false;
  }
  const auto & q = tf.transform.rotation;
  r = pixel_to_bearing(
    detection_->bbox.center.position.x, detection_->bbox.center.position.y, k_,
    Eigen::Quaterniond(q.w, q.x, q.y, q.z));
  return true;
}

void HeadTracker::pid_cycle(double pan, double tilt, double dt)
{
  Bearing r, ff;
  double latency = 0.0;
  if (!reference(r, ff, latency)) {
    pan_pid_.reset();
    tilt_pid_.reset();
    if (last_seen_.nanoseconds() == 0) {last_seen_ = now();}
    const bool scan = get_parameter("scan_when_lost").as_bool() &&
      (now() - last_seen_).seconds() > get_parameter("lost_timeout").as_double();
    if (!scan) {
      publish_command(pan, tilt, 0.0, 0.0, 0.2);   // short loss: hold, do not recentre
      return;
    }
    // search: triangle sweep of the pan, tilt towards the floor
    const double A = get_parameter("scan_amplitude").as_double();
    const double w = get_parameter("scan_rate").as_double();
    scan_phase_ += dt * w / (4.0 * A);   // one period = 4 A / w seconds
    const double ph = scan_phase_ - std::floor(scan_phase_);
    const double target = A * (ph < 0.5 ? 4.0 * ph - 1.0 : 3.0 - 4.0 * ph);
    const double T = 1.0 / rate_hz_;
    const double u_pan = std::clamp(3.0 * (target - pan), -1.5 * w, 1.5 * w);
    const double u_tilt = std::clamp(3.0 * (get_parameter("scan_tilt").as_double() - tilt), -1.0, 1.0);
    publish_command(pan + u_pan * T, tilt + u_tilt * T, u_pan, u_tilt, T);
    return;
  }
  last_seen_ = now();
  latencies_.push_back(latency);
  const double u_max = get_parameter("u_max").as_double();
  // P4: the base turning at w rotates head_base; the pan joint must turn at -w to stay still
  const double base_ff = get_parameter("base_feedforward").as_bool() ? -base_rate_ : 0.0;
  const double u_pan = std::clamp(pan_pid_.update(r.pan, pan, dt) + ff.pan + base_ff, -u_max, u_max);
  const double u_tilt = std::clamp(tilt_pid_.update(r.tilt, tilt, dt) + ff.tilt, -u_max, u_max);
  const double T = 1.0 / rate_hz_;
  // velocity command realised as a one-period trajectory: pan(t+T) = pan + u T
  publish_command(pan + u_pan * T, tilt + u_tilt * T, u_pan, u_tilt, T);
}

void HeadTracker::publish_command(
  double pan_cmd, double tilt_cmd, double v_pan, double v_tilt, double T)
{
  if (!cmd_pub_ || !cmd_pub_->is_activated()) {return;}
  trajectory_msgs::msg::JointTrajectory msg;
  msg.header.stamp.sec = 0;   // zero stamp: start now (joint_trajectory_controller convention)
  msg.joint_names = joints_;
  msg.points.resize(1);
  msg.points[0].positions = {std::clamp(pan_cmd, -2.0, 2.0), std::clamp(tilt_cmd, -0.8, 0.8)};
  msg.points[0].velocities = {v_pan, v_tilt};
  msg.points[0].time_from_start = rclcpp::Duration::from_seconds(T);
  cmd_pub_->publish(msg);
}

void HeadTracker::publish_timing()
{
  if ((now() - last_timing_pub_).seconds() < 2.0 || periods_.empty()) {return;}
  dashgo_interfaces::msg::LoopTiming m;
  m.header.stamp = now();
  m.loop = "head_tracker/" + law_;
  m.period_nominal = 1.0 / rate_hz_;
  const double n = static_cast<double>(periods_.size());
  m.period_mean = std::accumulate(periods_.begin(), periods_.end(), 0.0) / n;
  double var = 0.0;
  for (double p : periods_) {var += (p - m.period_mean) * (p - m.period_mean);}
  m.period_std = std::sqrt(var / n);
  m.period_max = *std::max_element(periods_.begin(), periods_.end());
  if (!latencies_.empty()) {
    m.latency_mean = std::accumulate(latencies_.begin(), latencies_.end(), 0.0) /
      static_cast<double>(latencies_.size());
    m.latency_max = *std::max_element(latencies_.begin(), latencies_.end());
  }
  m.samples = static_cast<uint32_t>(periods_.size());
  timing_pub_->publish(m);
  periods_.clear();
  latencies_.clear();
  last_timing_pub_ = now();
}

}  // namespace dashgo_head
