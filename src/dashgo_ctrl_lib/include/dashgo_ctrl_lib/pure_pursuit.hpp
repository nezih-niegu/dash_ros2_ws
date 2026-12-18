// Project 7: (regulated) pure pursuit.
//
// The lookahead point (x_L, y_L) is where a circle of radius L around the robot leaves the path.
// The arc through the robot (tangent to its heading) and that point has curvature
//     kappa = 2 y_L / (x_L^2 + y_L^2)
// Command: v from the desired speed, regulated down on tight curves and near the goal,
//          w = v * kappa.  If w saturates, v is scaled so the curvature is kept.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "dashgo_ctrl_lib/geometry.hpp"

namespace dashgo_ctrl
{

struct PurePursuitParams
{
  double lookahead{0.6};          // L [m]
  double v_desired{0.3};
  double v_min{0.05};
  double w_max{1.2};
  double regulate_radius{0.9};    // slow down when the arc radius is below this [m]
  double approach_distance{0.6};  // slow down this close to the goal [m]
  double rotate_threshold{1.2};   // |angle to lookahead| above this: rotate in place [rad]
};

struct PurePursuitResult
{
  Vec2 lookahead_point;
  double curvature{0.0};
  Twist2 cmd;
  bool rotating{false};
};

// Intersection of the circle |p| = L with segment a->b; returns the parameter t in [0,1]
// of the intersection furthest along the segment, or -1 if there is none.
inline double circle_segment(const Vec2 & a, const Vec2 & b, double L)
{
  const Vec2 d = b - a;
  const double A = d.dot(d);
  if (A < 1e-12) {
    return -1.0;
  }
  const double B = 2.0 * a.dot(d);
  const double C = a.dot(a) - L * L;
  const double disc = B * B - 4.0 * A * C;
  if (disc < 0.0) {
    return -1.0;
  }
  const double t = (-B + std::sqrt(disc)) / (2.0 * A);
  return (t >= 0.0 && t <= 1.0) ? t : -1.0;
}

// path: points in the ROBOT frame, ordered from start to goal.
inline Vec2 lookahead_point(const std::vector<Vec2> & path, double L)
{
  // TODO(student) [P7]: write this part, the tests tell you what it must do
  (void)path; (void)L; return {L, 0.0};
}

inline PurePursuitResult pure_pursuit(
  const std::vector<Vec2> & path, double distance_to_goal, const PurePursuitParams & p)
{
  PurePursuitResult r;
  r.lookahead_point = lookahead_point(path, p.lookahead);
  const Vec2 & q = r.lookahead_point;
  const double d2 = q.dot(q);
  if (d2 < 1e-9) {
    return r;
  }
  const double ang = std::atan2(q.y, q.x);
  if (std::fabs(ang) > p.rotate_threshold) {
    r.rotating = true;
    r.cmd.w = std::clamp(1.5 * ang, -p.w_max, p.w_max);
    return r;
  }
  // TODO(student) [P7]: write this part, the tests tell you what it must do
  r.curvature = 0.0; r.cmd = {p.v_desired, 0.0};
  return r;
}

}  // namespace dashgo_ctrl
