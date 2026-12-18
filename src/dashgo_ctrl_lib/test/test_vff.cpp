// Project 5 tests
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "dashgo_ctrl_lib/vff.hpp"

using namespace dashgo_ctrl;

// a straight wall perpendicular to x at distance d, seen by a laser with n beams over 360 deg
static std::vector<float> wall_scan(double d, int n, double * inc)
{
  *inc = 2.0 * M_PI / n;
  std::vector<float> r(n, std::numeric_limits<float>::infinity());
  for (int i = 0; i < n; ++i) {
    const double a = -M_PI + *inc * i;
    if (std::cos(a) > 0.05) {
      r[i] = static_cast<float>(d / std::cos(a));
    }
  }
  return r;
}

TEST(Vff, ScanToPointsSkipsInvalidReadings)
{
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> r{1.0f, inf, -inf, std::nanf(""), 0.01f, 50.0f, 2.0f};
  EXPECT_EQ(scan_to_points(0.0, 0.1, r, 0.05, 20.0).size(), 2u);
}

TEST(Vff, NothingAroundGoForward)
{
  VffParams p;
  const auto r = vff({}, 0.01, std::nullopt, p);
  EXPECT_NEAR(r.cmd.v, std::min(p.k_v * p.k_att, p.v_max), 1e-9);
  EXPECT_NEAR(r.cmd.w, 0.0, 1e-12);
}

TEST(Vff, ObstacleOnTheLeftTurnsRight)
{
  VffParams p;
  std::vector<Vec2> pts{{0.55, 0.15}};
  const auto r = vff(pts, 0.05, std::nullopt, p);
  EXPECT_LT(r.repulsive.x, 0.0);
  EXPECT_LT(r.repulsive.y, 0.0);
  EXPECT_LT(r.cmd.w, 0.0);
}

TEST(Vff, ForceIndependentOfTheNumberOfBeams)
{
  VffParams p;
  double inc1, inc2;
  const auto s1 = wall_scan(0.7, 360, &inc1);
  const auto s2 = wall_scan(0.7, 1440, &inc2);
  const auto f1 = vff_repulsive(scan_to_points(-M_PI, inc1, s1, 0.05, 20.0), inc1, p);
  const auto f2 = vff_repulsive(scan_to_points(-M_PI, inc2, s2, 0.05, 20.0), inc2, p);
  EXPECT_NEAR(f1.x, f2.x, 0.02 * std::fabs(f2.x));
}

TEST(Vff, ForcePointingBackwardsStopsTheRobot)
{
  VffParams p;
  std::vector<Vec2> pts{{0.35, 0.0}};  // almost touching, straight ahead
  const auto r = vff(pts, 0.2, std::nullopt, p);
  EXPECT_LT(r.total.x, 0.0);
  EXPECT_DOUBLE_EQ(r.cmd.v, 0.0);
  // the book's law still drives forward at full speed into it
  EXPECT_GT(book_vff(pts).v, 0.25);
}

TEST(Vff, WallBetweenRobotAndGoalIsALocalMinimum)
{
  // robot on the x axis facing a long wall at x = 2, goal at x = 4 behind it
  VffParams p;
  Pose2 robot{0.0, 0.0, 0.0};
  const Vec2 goal_w{4.0, 0.0};
  for (int k = 0; k < 4000; ++k) {
    std::vector<Vec2> pts;
    for (double y = -3.0; y <= 3.0; y += 0.02) {
      pts.push_back(robot.to_local({2.0, y}));
    }
    const auto r = vff(pts, 0.01, robot.to_local(goal_w), p);
    robot.x += r.cmd.v * std::cos(robot.theta) * 0.01;
    robot.y += r.cmd.v * std::sin(robot.theta) * 0.01;
    robot.theta += r.cmd.w * 0.01;
  }
  EXPECT_LT(robot.x, 2.0 - p.robot_radius);         // never crosses the wall
  EXPECT_GT(robot.x, 0.5);                          // but it did move towards it
  EXPECT_NEAR(robot.y, 0.0, 1e-6);                  // and is stuck on the axis: F = 0
}
