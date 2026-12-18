// Small 2D helpers shared by the projects (REP-103: x forward, y left, angles CCW).
#pragma once

#include <cmath>
#include <vector>

namespace dashgo_ctrl
{

struct Vec2
{
  double x{0.0};
  double y{0.0};
  Vec2 operator+(const Vec2 & o) const {return {x + o.x, y + o.y};}
  Vec2 operator-(const Vec2 & o) const {return {x - o.x, y - o.y};}
  Vec2 operator*(double k) const {return {x * k, y * k};}
  double norm() const {return std::hypot(x, y);}
  double dot(const Vec2 & o) const {return x * o.x + y * o.y;}
};

struct Twist2
{
  double v{0.0};   // linear.x [m/s]
  double w{0.0};   // angular.z [rad/s]
};

inline double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

// SE(2) pose and the change of frame used by every project:
//   p_robot = R(-theta) (p_world - t)
struct Pose2
{
  double x{0.0}, y{0.0}, theta{0.0};
  Vec2 to_local(const Vec2 & p) const
  {
    const double c = std::cos(theta), s = std::sin(theta);
    const double dx = p.x - x, dy = p.y - y;
    return {c * dx + s * dy, -s * dx + c * dy};
  }
  Vec2 to_world(const Vec2 & p) const
  {
    const double c = std::cos(theta), s = std::sin(theta);
    return {x + c * p.x - s * p.y, y + s * p.x + c * p.y};
  }
};

// sensor_msgs/LaserScan semantics: skip NaN, +/-inf and readings outside [range_min, range_max].
inline std::vector<Vec2> scan_to_points(
  double angle_min, double angle_increment, const std::vector<float> & ranges,
  double range_min, double range_max)
{
  std::vector<Vec2> pts;
  pts.reserve(ranges.size());
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }
    const double a = angle_min + angle_increment * static_cast<double>(i);
    pts.push_back({r * std::cos(a), r * std::sin(a)});
  }
  return pts;
}

}  // namespace dashgo_ctrl
