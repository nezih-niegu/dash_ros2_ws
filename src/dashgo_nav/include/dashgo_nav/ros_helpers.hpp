// Shared ROS glue for the navigation projects: scans to points in base_link, poses from tf2.
#pragma once

#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "dashgo_ctrl_lib/geometry.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"

namespace dashgo_nav
{

inline double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// Robot pose in `world` (odom) from tf2, at the latest available time.
inline std::optional<dashgo_ctrl::Pose2> lookup_pose(
  tf2_ros::Buffer & tf, const std::string & world, const std::string & base)
{
  try {
    const auto t = tf.lookupTransform(world, base, tf2::TimePointZero);
    return dashgo_ctrl::Pose2{t.transform.translation.x, t.transform.translation.y,
      yaw_of(t.transform.rotation)};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

// LaserScan -> valid points in the base frame (laser pose from tf2, usually static).
inline std::vector<dashgo_ctrl::Vec2> scan_points_in_base(
  const sensor_msgs::msg::LaserScan & s, tf2_ros::Buffer & tf, const std::string & base)
{
  auto pts = dashgo_ctrl::scan_to_points(
    s.angle_min, s.angle_increment, s.ranges, s.range_min, s.range_max);
  if (s.header.frame_id == base) {
    return pts;
  }
  try {
    const auto t = tf.lookupTransform(base, s.header.frame_id, tf2::TimePointZero);
    const dashgo_ctrl::Pose2 laser{t.transform.translation.x, t.transform.translation.y,
      yaw_of(t.transform.rotation)};
    for (auto & p : pts) {
      p = laser.to_world(p);   // laser frame -> base frame
    }
  } catch (const tf2::TransformException &) {
  }
  return pts;
}

// Smallest range in a sector [-half, half] around angle `center` (laser frame).
inline double sector_min(const sensor_msgs::msg::LaserScan & s, double center, double half)
{
  double m = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < s.ranges.size(); ++i) {
    const double a = dashgo_ctrl::wrap(s.angle_min + s.angle_increment * i - center);
    const double r = s.ranges[i];
    if (std::fabs(a) <= half && std::isfinite(r) && r >= s.range_min && r <= s.range_max) {
      m = std::min(m, r);
    }
  }
  return m;
}

// Closest obstacle in the corridor the robot sweeps when it drives straight on:
// points ahead (x > 0) with |y| < half_width. Returns the distance along x.
inline double corridor_min(const std::vector<dashgo_ctrl::Vec2> & pts, double half_width)
{
  double m = std::numeric_limits<double>::infinity();
  for (const auto & p : pts) {
    if (p.x > 0.0 && std::fabs(p.y) < half_width) {
      m = std::min(m, p.x);
    }
  }
  return m;
}

inline geometry_msgs::msg::TwistStamped make_cmd(
  const rclcpp::Time & t, const std::string & frame, double v, double w)
{
  geometry_msgs::msg::TwistStamped c;
  c.header.stamp = t;
  c.header.frame_id = frame;
  c.twist.linear.x = v;
  c.twist.angular.z = w;
  return c;
}

}  // namespace dashgo_nav
