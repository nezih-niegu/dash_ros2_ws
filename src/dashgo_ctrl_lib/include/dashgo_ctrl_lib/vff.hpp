// Project 5: virtual force fields as potential fields (Khatib 1986).
//
//   U_att(p) = k_att * |p - g|              (conic: constant pull, no runaway far away)
//   U_rep(p) = 1/2 k_rep (1/d - 1/d0)^2     for every obstacle point with d < d0
//   F = -grad U = F_att + sum F_rep
//   |F_rep| = k_rep (1/d - 1/d0) / d^2, pointing away from the obstacle
//
// Each laser point is weighted by its angular width (dtheta / pi), so the force does not
// depend on how many beams the laser has.
//
// From force to a unicycle command: a = atan2(Fy, Fx),
//   v = clamp(k_v |F| cos a, 0, v_max)     (never drive towards a force that points back)
//   w = clamp(k_w a, -w_max, w_max)
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "dashgo_ctrl_lib/geometry.hpp"

namespace dashgo_ctrl
{

struct VffParams
{
  double k_att{1.0};
  double k_rep{0.05};
  double d0{1.0};             // influence distance [m]
  double robot_radius{0.25};  // distances are measured from the robot's skin
  double d_min{0.05};         // floor for d, avoids 1/0
  double k_v{0.3};
  double k_w{1.2};
  double v_max{0.3};
  double w_max{1.0};
};

struct VffResult
{
  Vec2 attractive, repulsive, total;
  Twist2 cmd;
};

inline Vec2 vff_attractive(const std::optional<Vec2> & goal, const VffParams & p)
{
  if (!goal) {
    return {p.k_att, 0.0};  // no goal: "go forward", as in the book
  }
  const double n = goal->norm();
  if (n < 1e-9) {
    return {0.0, 0.0};
  }
  return (*goal) * (p.k_att * std::min(n, 1.0) / n);  // conic far away, quadratic near
}

inline Vec2 vff_repulsive(
  const std::vector<Vec2> & points, double angle_increment, const VffParams & p)
{
  Vec2 f;
  // TODO(student) [P5]: write this part, the tests tell you what it must do
  (void)points; (void)angle_increment; (void)p;
  return f;
}

inline Twist2 force_to_twist(const Vec2 & f, const VffParams & p)
{
  Twist2 t;
  // TODO(student) [P5]: write this part, the tests tell you what it must do
  (void)f; (void)p;
  return t;
}

inline VffResult vff(
  const std::vector<Vec2> & points, double angle_increment,
  const std::optional<Vec2> & goal, const VffParams & p)
{
  VffResult r;
  r.attractive = vff_attractive(goal, p);
  r.repulsive = vff_repulsive(points, angle_increment, p);
  r.total = r.attractive + r.repulsive;
  r.cmd = force_to_twist(r.total, p);
  return r;
}

// The book's version (br2_vff_avoidance): nearest point only, linear magnitude,
// v = |F| even when F points backwards, w = atan2(F) clamped.
inline Twist2 book_vff(const std::vector<Vec2> & points)
{
  const double OBSTACLE_DISTANCE = 1.0;
  Vec2 att{OBSTACLE_DISTANCE, 0.0}, rep;
  double dmin = 1e9;
  Vec2 nearest;
  for (const auto & q : points) {
    if (q.norm() < dmin) {
      dmin = q.norm();
      nearest = q;
    }
  }
  if (dmin < OBSTACLE_DISTANCE) {
    const double ang = std::atan2(nearest.y, nearest.x) + M_PI;
    const double c = OBSTACLE_DISTANCE - dmin;
    rep = {std::cos(ang) * c, std::sin(ang) * c};
  }
  const Vec2 res = att + rep;
  return {std::clamp(res.norm(), 0.0, 0.3), std::clamp(std::atan2(res.y, res.x), -0.5, 0.5)};
}

}  // namespace dashgo_ctrl
