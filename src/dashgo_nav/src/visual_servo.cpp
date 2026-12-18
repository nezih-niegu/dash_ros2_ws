// Capstone (P8): visual servoing of the base, behind a standard action.
//
// Action dashgo_interfaces/action/ApproachObject on `approach_object`:
//   goal: stand-off d*, mode ibvs | pbvs     feedback: rho, beta, V, visible
// Features (rho, beta), law dashgo_ctrl::servo_law (Lyapunov, see visual_servo.hpp):
//   ibvs  beta = bearing of the Kalman estimate (P3, head_base ~ base_link) predicted to now
//         rho  = from the apparent size of the latest detection: D = 2 f r / s * |ray|,
//                rho = sqrt(D^2 - h^2), h = camera height above the ball's centre; low-pass filtered
//         needs the object in view: aborts after lost_timeout without detections
//   pbvs  rho, beta from the object's position in odom (object_localizer) and the robot's pose
//         keeps going through short occlusions (the estimate does not move)
// Then the safety layer of P7 (slow down near obstacles, steer away in proportion to v).
// Success: |rho - d*| < tol_rho and |beta| < tol_beta for `settle` seconds.
#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "dashgo_ctrl_lib/visual_servo.hpp"
#include "dashgo_ctrl_lib/vff.hpp"
#include "dashgo_interfaces/action/approach_object.hpp"
#include "dashgo_interfaces/msg/object_estimate.hpp"
#include "dashgo_interfaces/msg/target_estimate.hpp"
#include "dashgo_nav/ros_helpers.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d.hpp"

namespace dashgo_nav
{

using Approach = dashgo_interfaces::action::ApproachObject;
using GoalHandle = rclcpp_action::ServerGoalHandle<Approach>;

class VisualServo : public rclcpp::Node
{
public:
  VisualServo()
  : Node("visual_servo")
  {
    base_ = declare_parameter("base_frame", "base_link");
    world_ = declare_parameter("world_frame", "odom");
    rate_ = declare_parameter("rate_hz", 20.0);
    p_.k_rho = declare_parameter("k_rho", p_.k_rho);
    p_.k_beta = declare_parameter("k_beta", p_.k_beta);
    p_.v_max = declare_parameter("v_max", p_.v_max);
    p_.w_max = declare_parameter("w_max", p_.w_max);
    radius_ = declare_parameter("object_radius", 0.08);
    fx_ = declare_parameter("fx", 554.26);
    cx_ = declare_parameter("width", 640.0) / 2.0;
    cy_ = declare_parameter("height", 480.0) / 2.0;
    rho_alpha_ = declare_parameter("range_filter", 0.3);     // low-pass of the size-based range
    lost_ibvs_ = declare_parameter("lost_timeout_ibvs", 1.5);
    lost_pbvs_ = declare_parameter("lost_timeout_pbvs", 10.0);
    tol_rho_ = declare_parameter("tolerance_distance", 0.08);
    tol_beta_ = declare_parameter("tolerance_bearing", 0.06);
    settle_ = declare_parameter("settle_time", 1.0);
    safety_ = declare_parameter("safety", true);
    stop_dist_ = declare_parameter("stop_distance", 0.30);
    slow_dist_ = declare_parameter("slow_distance", 0.9);
    k_avoid_ = declare_parameter("k_avoid", 1.5);
    vff_.d0 = slow_dist_;

    tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::SharedPtr s) {scan_ = s;});
    det_sub_ = create_subscription<vision_msgs::msg::Detection2D>(
      "detection", rclcpp::SensorDataQoS(),
      std::bind(&VisualServo::on_detection, this, std::placeholders::_1));
    est_sub_ = create_subscription<dashgo_interfaces::msg::TargetEstimate>(
      "target_estimate", 10, [this](dashgo_interfaces::msg::TargetEstimate::SharedPtr m) {bearing_ = m;});
    obj_sub_ = create_subscription<dashgo_interfaces::msg::ObjectEstimate>(
      "object_estimate", 10, [this](dashgo_interfaces::msg::ObjectEstimate::SharedPtr m) {object_ = m;});
    server_ = rclcpp_action::create_server<Approach>(
      this, "approach_object",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Approach::Goal> g) {
        return (g->mode == "ibvs" || g->mode == "pbvs") && g->standoff > 0.0 ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> gh) {
        std::lock_guard<std::mutex> l(m_);
        if (goal_ && goal_->is_active()) {
          goal_->abort(std::make_shared<Approach::Result>());
        }
        goal_ = gh;
        p_.standoff = gh->get_goal()->standoff;
        mode_ = gh->get_goal()->mode;
        start_ = now();
        inside_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        RCLCPP_INFO(get_logger(), "approach: %s, stand-off %.2f m", mode_.c_str(), p_.standoff);
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_), std::bind(&VisualServo::cycle, this));
  }

private:
  // IBVS range from the apparent size of the ball
  void on_detection(vision_msgs::msg::Detection2D::SharedPtr d)
  {
    last_det_ = now();
    geometry_msgs::msg::TransformStamped tc;
    try {
      tc = tf_->lookupTransform(base_, d->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }
    const double h = tc.transform.translation.z - radius_;
    const double rx = (d->bbox.center.position.x - cx_) / fx_, ry = (d->bbox.center.position.y - cy_) / fx_;
    // TODO(student) [P8]: write this part, the tests tell you what it must do
    (void)h; (void)rx; (void)ry; rho_img_ = 1.0;
  }

  bool features(double & rho, double & beta, bool & visible)
  {
    visible = last_det_.nanoseconds() > 0 && (now() - last_det_).seconds() < 0.3;
    if (mode_ == "ibvs") {
      if (!bearing_ || !bearing_->valid || rho_img_ <= 0.0) {return false;}
      const double age = (now() - rclcpp::Time(bearing_->header.stamp)).seconds();
      beta = bearing_->pan + bearing_->pan_rate * std::clamp(age, 0.0, 0.3);
      rho = rho_img_;
      return true;
    }
    if (!object_ || !object_->valid) {return false;}
    const auto pose = lookup_pose(*tf_, object_->header.frame_id, base_);
    if (!pose) {return false;}
    const dashgo_ctrl::Vec2 l = pose->to_local({object_->x, object_->y});
    rho = l.norm();
    beta = std::atan2(l.y, l.x);
    return true;
  }

  void finish(bool ok, double rho, double beta, const std::string & msg)
  {
    cmd_pub_->publish(make_cmd(now(), base_, 0.0, 0.0));
    if (goal_ && goal_->is_active()) {
      auto r = std::make_shared<Approach::Result>();
      r->reached = ok;
      r->distance = rho;
      r->bearing = beta;
      r->message = msg;
      ok ? goal_->succeed(r) : goal_->abort(r);
    }
    RCLCPP_INFO(get_logger(), "approach %s: %s (rho %.3f m, beta %.1f deg, %.1f s)",
      ok ? "reached" : "aborted", msg.c_str(), rho, beta * 57.2958, (now() - start_).seconds());
    goal_.reset();
  }

  void cycle()
  {
    std::lock_guard<std::mutex> l(m_);
    if (!goal_) {return;}
    if (goal_->is_canceling()) {
      goal_->canceled(std::make_shared<Approach::Result>());
      goal_.reset();
      cmd_pub_->publish(make_cmd(now(), base_, 0.0, 0.0));
      return;
    }
    double rho = 0.0, beta = 0.0;
    bool visible = false;
    const bool ok = features(rho, beta, visible);
    const double unseen = last_det_.nanoseconds() > 0 ? (now() - last_det_).seconds() : 1e9;
    const double lost = mode_ == "ibvs" ? lost_ibvs_ : lost_pbvs_;
    if (!ok || unseen > lost) {
      finish(false, rho, beta, ok ? "object lost" : "no estimate");
      return;
    }
    // done?
    if (std::fabs(rho - p_.standoff) < tol_rho_ && std::fabs(beta) < tol_beta_) {
      if (inside_since_.nanoseconds() == 0) {inside_since_ = now();}
      if ((now() - inside_since_).seconds() > settle_) {
        finish(true, rho, beta, "reached");
        return;
      }
    } else {
      inside_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }

    auto u = dashgo_ctrl::servo_law(rho, beta, p_);
    if (safety_ && scan_) {   // P7 safety layer
      // slow down on what the body will sweep (P6 guard), steer away from the rest (P5)
      const auto pts = scan_points_in_base(*scan_, *tf_, base_);
      const double front = corridor_min(pts, 0.30);
      const double scale = std::clamp((front - stop_dist_) / (slow_dist_ - stop_dist_), 0.0, 1.0);
      const auto rep = dashgo_ctrl::vff_repulsive(pts, scan_->angle_increment, vff_);
      u.w = std::clamp(u.w + k_avoid_ * rep.y * (std::max(u.v, 0.0) / p_.v_max), -p_.w_max, p_.w_max);
      if (u.v > 0.0) {u.v *= scale;}
    }
    cmd_pub_->publish(make_cmd(now(), base_, u.v, u.w));
    auto fb = std::make_shared<Approach::Feedback>();
    fb->distance = rho;
    fb->bearing = beta;
    fb->lyapunov = dashgo_ctrl::servo_lyapunov(rho, beta, p_);
    fb->visible = visible;
    goal_->publish_feedback(fb);
  }

  std::string base_, world_, mode_{"ibvs"};
  double rate_, radius_, fx_, cx_, cy_, rho_alpha_, lost_ibvs_, lost_pbvs_, tol_rho_, tol_beta_, settle_;
  bool safety_;
  double stop_dist_, slow_dist_, k_avoid_;
  dashgo_ctrl::ServoParams p_;
  dashgo_ctrl::VffParams vff_;
  double rho_img_{-1.0};
  rclcpp::Time last_det_{0, 0, RCL_ROS_TIME}, start_, inside_since_{0, 0, RCL_ROS_TIME};
  dashgo_interfaces::msg::TargetEstimate::SharedPtr bearing_;
  dashgo_interfaces::msg::ObjectEstimate::SharedPtr object_;
  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  std::mutex m_;
  std::shared_ptr<GoalHandle> goal_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2D>::SharedPtr det_sub_;
  rclcpp::Subscription<dashgo_interfaces::msg::TargetEstimate>::SharedPtr est_sub_;
  rclcpp::Subscription<dashgo_interfaces::msg::ObjectEstimate>::SharedPtr obj_sub_;
  rclcpp_action::Server<Approach>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dashgo_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dashgo_nav::VisualServo>());
  rclcpp::shutdown();
  return 0;
}
