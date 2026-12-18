// Project 7: pure pursuit behind the standard Nav2 interface.
//
// Serves the nav2_msgs/action/FollowPath action on `follow_path`, exactly what Nav2's
// controller_server offers, so any BT or tool that drives Nav2 can drive this node.
// Also follows a nav_msgs/Path published on `plan` (latched) when follow_topic is true.
//
// Each cycle (rate_hz): robot pose from tf2 (odom -> base_link), path into the robot frame,
// dashgo_ctrl::pure_pursuit, then an optional safety layer (Project 5 inside Project 7):
//   v <- v * clamp((d_front - stop) / (slow - stop), 0, 1)     slow down near obstacles
//   w <- w + k_avoid * F_rep.y                                  steer away from them
#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "dashgo_ctrl_lib/pure_pursuit.hpp"
#include "dashgo_ctrl_lib/vff.hpp"
#include "dashgo_nav/ros_helpers.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

namespace dashgo_nav
{

using FollowPath = nav2_msgs::action::FollowPath;
using GoalHandle = rclcpp_action::ServerGoalHandle<FollowPath>;

class PathFollower : public rclcpp::Node
{
public:
  PathFollower()
  : Node("path_follower")
  {
    base_ = declare_parameter("base_frame", "base_link");
    world_ = declare_parameter("world_frame", "odom");
    rate_ = declare_parameter("rate_hz", 20.0);
    pp_.lookahead = declare_parameter("lookahead", pp_.lookahead);
    pp_.v_desired = declare_parameter("v_desired", pp_.v_desired);
    pp_.w_max = declare_parameter("w_max", pp_.w_max);
    pp_.regulate_radius = declare_parameter("regulate_radius", pp_.regulate_radius);
    pp_.approach_distance = declare_parameter("approach_distance", pp_.approach_distance);
    goal_tol_ = declare_parameter("goal_tolerance", 0.1);
    safety_ = declare_parameter("safety", true);
    stop_dist_ = declare_parameter("stop_distance", 0.30);   // from the laser: 0.09 m of skin
    slow_dist_ = declare_parameter("slow_distance", 0.9);
    k_avoid_ = declare_parameter("k_avoid", 1.5);
    follow_topic_ = declare_parameter("follow_topic", true);
    progress_distance_ = declare_parameter("progress_distance", 0.1);   // Nav2 SimpleProgressChecker
    progress_time_ = declare_parameter("progress_time", 10.0);
    vff_.d0 = slow_dist_;

    tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("~/lookahead", 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr s) {scan_ = s;});
    plan_sub_ = create_subscription<nav_msgs::msg::Path>(
      "plan", rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::Path::SharedPtr p) {
        if (follow_topic_) {
          std::lock_guard<std::mutex> l(m_);
          if (rclcpp::Time(p->header.stamp) != last_plan_stamp_) {   // same plan again: keep going
            last_plan_stamp_ = rclcpp::Time(p->header.stamp);
            set_path(*p);
          }
        }
      });
    server_ = rclcpp_action::create_server<FollowPath>(
      this, "follow_path",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPath::Goal> g) {
        return g->path.poses.empty() ? rclcpp_action::GoalResponse::REJECT :
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> gh) {
        std::lock_guard<std::mutex> l(m_);
        if (goal_ && goal_->is_active()) {   // a new goal preempts the old one
          auto r = std::make_shared<FollowPath::Result>();
          goal_->abort(r);
        }
        goal_ = gh;
        set_path(gh->get_goal()->path);
      });
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_), std::bind(&PathFollower::cycle, this));
  }

private:
  void set_path(const nav_msgs::msg::Path & p)
  {
    path_.clear();
    for (const auto & ps : p.poses) {
      path_.push_back({ps.pose.position.x, ps.pose.position.y});
    }
    frame_ = p.header.frame_id.empty() ? world_ : p.header.frame_id;
    idx_ = 0;
    progress_stamp_ = now();
    have_progress_pose_ = false;
  }

  // Progress along the path: the closest vertex, searched only a little ahead of the last
  // one, so a closed or self-crossing path is followed in order (Nav2 prunes the plan alike).
  size_t progress(const dashgo_ctrl::Pose2 & pose)
  {
    const size_t end = std::min(path_.size(), idx_ + 40);   // about 2 m ahead
    double best = 1e18;
    size_t best_i = idx_;
    for (size_t i = idx_; i < end; ++i) {
      const double d = (path_[i] - dashgo_ctrl::Vec2{pose.x, pose.y}).norm();
      if (d < best) {
        best = d;
        best_i = i;
      }
    }
    return best_i;
  }

  void finish(bool ok, uint16_t code, const std::string & msg)
  {
    path_.clear();
    cmd_pub_->publish(make_cmd(now(), base_, 0.0, 0.0));
    if (goal_ && goal_->is_active()) {
      auto r = std::make_shared<FollowPath::Result>();
      r->error_code = code;
      r->error_msg = msg;
      ok ? goal_->succeed(r) : goal_->abort(r);
    }
    goal_.reset();
  }

  void cycle()
  {
    std::lock_guard<std::mutex> l(m_);
    if (goal_ && goal_->is_canceling()) {
      auto r = std::make_shared<FollowPath::Result>();
      goal_->canceled(r);
      goal_.reset();
      path_.clear();
      cmd_pub_->publish(make_cmd(now(), base_, 0.0, 0.0));
      return;
    }
    if (path_.empty()) {return;}
    const auto pose = lookup_pose(*tf_, frame_, base_);
    if (!pose) {   // at start-up tf2 may not have the transform yet: wait up to 2 s
      if (++tf_failures_ > static_cast<int>(2.0 * rate_)) {
        finish(false, FollowPath::Result::TF_ERROR, "no transform " + frame_ + " -> " + base_);
      }
      return;
    }
    tf_failures_ = 0;
    // progress checker: the robot must move progress_distance every progress_time
    if (!have_progress_pose_ ||
      std::hypot(pose->x - progress_pose_.x, pose->y - progress_pose_.y) > progress_distance_)
    {
      progress_pose_ = *pose;
      progress_stamp_ = now();
      have_progress_pose_ = true;
    } else if ((now() - progress_stamp_).seconds() > progress_time_) {
      RCLCPP_WARN(get_logger(), "no progress for %.0f s: aborting the path", progress_time_);
      finish(false, FollowPath::Result::FAILED_TO_MAKE_PROGRESS, "no progress");
      return;
    }
    idx_ = progress(*pose);
    std::vector<dashgo_ctrl::Vec2> local;
    local.reserve(path_.size() - idx_);
    for (size_t i = idx_; i < path_.size(); ++i) {local.push_back(pose->to_local(path_[i]));}
    double to_goal = local.front().norm();   // remaining length ALONG the path
    for (size_t i = 1; i < local.size(); ++i) {to_goal += (local[i] - local[i - 1]).norm();}
    if (to_goal < goal_tol_) {
      finish(true, FollowPath::Result::NONE, "");
      return;
    }
    auto r = dashgo_ctrl::pure_pursuit(local, to_goal, pp_);
    double v = r.cmd.v, w = r.cmd.w;

    // TODO(student) [P7]: write this part, the tests tell you what it must do
    // TODO: safety layer (slow down and steer away near obstacles)

    cmd_pub_->publish(make_cmd(now(), base_, v, w));
    if (goal_) {
      auto fb = std::make_shared<FollowPath::Feedback>();
      fb->distance_to_goal = static_cast<float>(to_goal);
      fb->speed = static_cast<float>(v);
      goal_->publish_feedback(fb);
    }
    visualization_msgs::msg::Marker m;
    m.header.frame_id = base_;
    m.header.stamp = now();
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.pose.position.x = r.lookahead_point.x;
    m.pose.position.y = r.lookahead_point.y;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 0.1;
    m.color.g = 1.0;
    m.color.a = 1.0;
    marker_pub_->publish(m);
  }

  std::string base_, world_, frame_;
  double rate_, goal_tol_, stop_dist_, slow_dist_, k_avoid_;
  bool safety_, follow_topic_;
  dashgo_ctrl::PurePursuitParams pp_;
  dashgo_ctrl::VffParams vff_;
  std::vector<dashgo_ctrl::Vec2> path_;
  size_t idx_{0};
  int tf_failures_{0};
  rclcpp::Time last_plan_stamp_{0, 0, RCL_ROS_TIME};
  double progress_distance_, progress_time_;
  dashgo_ctrl::Pose2 progress_pose_;
  rclcpp::Time progress_stamp_;
  bool have_progress_pose_{false};
  std::mutex m_;
  std::shared_ptr<GoalHandle> goal_;
  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp_action::Server<FollowPath>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dashgo_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dashgo_nav::PathFollower>());
  rclcpp::shutdown();
  return 0;
}
