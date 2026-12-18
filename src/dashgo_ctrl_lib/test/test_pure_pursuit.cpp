// Project 7 tests
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "dashgo_ctrl_lib/pure_pursuit.hpp"

using namespace dashgo_ctrl;

static std::vector<Vec2> line_world(double y, double x0, double x1)
{
  std::vector<Vec2> p;
  for (double x = x0; x <= x1 + 1e-9; x += 0.05) {
    p.push_back({x, y});
  }
  return p;
}

static std::vector<Vec2> to_local(const Pose2 & pose, const std::vector<Vec2> & w)
{
  std::vector<Vec2> l;
  for (const auto & q : w) {l.push_back(pose.to_local(q));}
  return l;
}

TEST(PurePursuit, CircleSegmentIntersection)
{
  EXPECT_NEAR(circle_segment({0.0, 0.0}, {2.0, 0.0}, 1.0), 0.5, 1e-12);
  EXPECT_LT(circle_segment({0.0, 2.0}, {2.0, 2.0}, 1.0), 0.0);
}

TEST(PurePursuit, StraightAheadHasZeroCurvature)
{
  PurePursuitParams p;
  const auto r = pure_pursuit(line_world(0.0, 0.0, 3.0), 3.0, p);
  EXPECT_NEAR(r.curvature, 0.0, 1e-9);
  EXPECT_NEAR(r.cmd.v, p.v_desired, 1e-9);
}

TEST(PurePursuit, CurvatureOfTheLateralOffset)
{
  PurePursuitParams p;
  const auto r = pure_pursuit(line_world(0.2, 0.0, 3.0), 3.0, p);
  EXPECT_NEAR(r.lookahead_point.y, 0.2, 1e-9);
  EXPECT_NEAR(r.curvature, 2.0 * 0.2 / (p.lookahead * p.lookahead), 1e-9);
}

TEST(PurePursuit, GoalInsideTheCircleIsTheTarget)
{
  PurePursuitParams p;
  const auto r = pure_pursuit(line_world(0.0, 0.0, 0.3), 0.3, p);
  EXPECT_NEAR(r.lookahead_point.x, 0.3, 1e-9);
  EXPECT_LT(r.cmd.v, p.v_desired);  // approach regulation
}

TEST(PurePursuit, PathBehindRotatesInPlace)
{
  PurePursuitParams p;
  const auto r = pure_pursuit(line_world(0.0, -3.0, -1.0), 1.0, p);
  EXPECT_TRUE(r.rotating);
  EXPECT_DOUBLE_EQ(r.cmd.v, 0.0);
}

TEST(PurePursuit, ConvergesToTheLineWithoutLargeOvershoot)
{
  PurePursuitParams p;
  Pose2 robot{0.0, 0.4, 0.0};
  const auto path = line_world(0.0, 0.0, 12.0);
  double min_y = 1.0;
  const double dt = 0.02;
  for (int k = 0; k < 2000 && robot.x < 10.0; ++k) {
    const auto r = pure_pursuit(to_local(robot, path), 12.0 - robot.x, p);
    robot.x += r.cmd.v * std::cos(robot.theta) * dt;
    robot.y += r.cmd.v * std::sin(robot.theta) * dt;
    robot.theta += r.cmd.w * dt;
    min_y = std::min(min_y, robot.y);
  }
  EXPECT_NEAR(robot.y, 0.0, 0.01);
  EXPECT_GT(min_y, -0.05);
}
