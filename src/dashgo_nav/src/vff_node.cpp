// Project 5: the book's AvoidanceNode, rewritten.
//
//   law:=book    nearest point only, v = |F| (drives forward even when F points back)
//   law:=khatib  every point inside d0, gradient of the repulsive potential, beam-count
//                independent, v = k_v |F| cos(angle of F)
// With a goal (geometry_msgs/PoseStamped on goal_pose, any frame tf2 can reach) the attractive
// force points at it; without one the robot "wants to go forward", as in the book.
//
// Book bugs fixed here: invalid ranges (inf/NaN, below range_min) were used, the debug marker
// had start/end swapped, frames were hard-coded, no stamp on Twist.
#include <memory>
#include <optional>
#include <string>

#include "dashgo_ctrl_lib/vff.hpp"
#include "dashgo_nav/ros_helpers.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace dashgo_nav
{

class VffNode : public rclcpp::Node
{
public:
  VffNode()
  : Node("avoidance_vff")
  {
    law_ = declare_parameter("law", "khatib");
    base_ = declare_parameter("base_frame", "base_link");
    world_ = declare_parameter("world_frame", "odom");
    p_.k_att = declare_parameter("k_att", p_.k_att);
    p_.k_rep = declare_parameter("k_rep", p_.k_rep);
    p_.d0 = declare_parameter("d0", p_.d0);
    p_.robot_radius = declare_parameter("robot_radius", p_.robot_radius);
    p_.k_v = declare_parameter("k_v", p_.k_v);
    p_.k_w = declare_parameter("k_w", p_.k_w);
    p_.v_max = declare_parameter("v_max", p_.v_max);
    p_.w_max = declare_parameter("w_max", p_.w_max);
    goal_tolerance_ = declare_parameter("goal_tolerance", 0.15);
    const double rate = declare_parameter("rate_hz", 20.0);

    tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    debug_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("vff_debug", 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr s) {scan_ = s;});
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "goal_pose", rclcpp::QoS(1).transient_local(),   // also get a goal published before we started
      [this](geometry_msgs::msg::PoseStamped::SharedPtr g) {goal_ = g;});
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), std::bind(&VffNode::cycle, this));
  }

private:
  void cycle()
  {
    // no recent scan: stop (the book returned without publishing, so the robot kept going)
    if (!scan_ || (now() - rclcpp::Time(scan_->header.stamp)).seconds() > 1.0) {
      cmd_pub_->publish(make_cmd(now(), base_, 0.0, 0.0));
      return;
    }
    const auto pts = scan_points_in_base(*scan_, *tf_, base_);

    std::optional<dashgo_ctrl::Vec2> goal;
    if (goal_) {
      try {
        auto g = *goal_;
        g.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);   // latest: goals are static
        const auto gb = tf_->transform(g, base_);
        goal = dashgo_ctrl::Vec2{gb.pose.position.x, gb.pose.position.y};
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "goal: %s", e.what());
      }
      if (goal && goal->norm() < goal_tolerance_) {
        cmd_pub_->publish(make_cmd(now(), base_, 0.0, 0.0));
        return;
      }
    }

    dashgo_ctrl::VffResult r;
    if (law_ == "book") {
      r.cmd = dashgo_ctrl::book_vff(pts);
    } else {
      r = dashgo_ctrl::vff(pts, scan_->angle_increment, goal, p_);
    }
    cmd_pub_->publish(make_cmd(now(), base_, r.cmd.v, r.cmd.w));
    if (debug_pub_->get_subscription_count() > 0) {
      publish_debug(r);
    }
  }

  void publish_debug(const dashgo_ctrl::VffResult & r)
  {
    visualization_msgs::msg::MarkerArray ma;
    const dashgo_ctrl::Vec2 vs[3] = {r.attractive, r.repulsive, r.total};
    const float rgb[3][3] = {{0.f, 0.f, 1.f}, {1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}};
    for (int i = 0; i < 3; ++i) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = base_;
      m.header.stamp = now();
      m.ns = "vff";
      m.id = i;
      m.type = visualization_msgs::msg::Marker::ARROW;
      m.action = visualization_msgs::msg::Marker::ADD;
      geometry_msgs::msg::Point a, b;
      b.x = vs[i].x;
      b.y = vs[i].y;
      m.points = {a, b};            // from the robot to the tip (the book had them swapped)
      m.scale.x = 0.04;
      m.scale.y = 0.08;
      m.color.r = rgb[i][0];
      m.color.g = rgb[i][1];
      m.color.b = rgb[i][2];
      m.color.a = 1.0;
      ma.markers.push_back(m);
    }
    debug_pub_->publish(ma);
  }

  std::string law_, base_, world_;
  dashgo_ctrl::VffParams p_;
  double goal_tolerance_;
  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  geometry_msgs::msg::PoseStamped::SharedPtr goal_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dashgo_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dashgo_nav::VffNode>());
  rclcpp::shutdown();
  return 0;
}
