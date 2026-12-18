// Capstone (P8) tests: the servo law and the geometry of the camera.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "dashgo_ctrl_lib/visual_servo.hpp"

using namespace dashgo_ctrl;

// rho, beta of an object at `obj` (world) seen from `pose`
static void features(const Pose2 & pose, const Vec2 & obj, double * rho, double * beta)
{
  const Vec2 l = pose.to_local(obj);
  *rho = l.norm();
  *beta = std::atan2(l.y, l.x);
}

TEST(VisualServo, LyapunovDerivativeIsNegativeWithoutSaturation)
{
  ServoParams p;
  p.v_max = p.w_max = 1e9;
  std::mt19937 gen(5);
  std::uniform_real_distribution<double> R(0.7, 5.0), B(-1.4, 1.4);
  for (int i = 0; i < 1000; ++i) {
    const double rho = R(gen), beta = B(gen);
    const Twist2 u = servo_law(rho, beta, p);
    const double drho = -u.v * std::cos(beta);
    const double dbeta = -u.w + u.v * std::sin(beta) / rho;
    const double dV = (rho - p.standoff) * drho + beta * dbeta;
    const double e = rho - p.standoff;
    EXPECT_NEAR(dV, -p.k_rho * e * e * std::cos(beta) * std::cos(beta) - p.k_beta * beta * beta, 1e-9);
    EXPECT_LE(dV, 1e-12);
  }
}

TEST(VisualServo, SaturationKeepsTheDirection)
{
  ServoParams p;
  const Twist2 u = servo_law(6.0, 0.8, p);
  ServoParams q = p;
  q.v_max = q.w_max = 1e9;
  const Twist2 raw = servo_law(6.0, 0.8, q);
  EXPECT_LE(std::fabs(u.v), p.v_max + 1e-12);
  EXPECT_LE(std::fabs(u.w), p.w_max + 1e-12);
  EXPECT_NEAR(u.w / u.v, raw.w / raw.v, 1e-9);
}

TEST(VisualServo, ReachesTheStandOffFacingTheObject)
{
  ServoParams p;
  for (const Vec2 obj : {Vec2{3.0, 1.5}, Vec2{-2.0, 2.0}, Vec2{0.5, -3.0}}) {
    Pose2 robot{0.0, 0.0, 0.0};
    double V_prev = 1e9;
    double rho = 0.0, beta = 0.0;
    for (int k = 0; k < 4000; ++k) {   // 40 s at 100 Hz
      features(robot, obj, &rho, &beta);
      const double V = servo_lyapunov(rho, beta, p);
      EXPECT_LE(V, V_prev + 1e-6);     // V never increases (Euler step small)
      V_prev = V;
      const Twist2 u = servo_law(rho, beta, p);
      robot.x += u.v * std::cos(robot.theta) * 0.01;
      robot.y += u.v * std::sin(robot.theta) * 0.01;
      robot.theta += u.w * 0.01;
    }
    EXPECT_NEAR(rho, p.standoff, 0.01) << obj.x << "," << obj.y;
    EXPECT_NEAR(beta, 0.0, 0.01);
  }
}

TEST(VisualServo, DepthFromApparentSize)
{
  EXPECT_NEAR(depth_from_size(2.0 * 554.26 * 0.08 / 2.5, 554.26, 0.08), 2.5, 1e-12);
}

TEST(VisualServo, RayHitsTheGround)
{
  const Eigen::Vector3d o(0.0, 0.0, 0.36);
  const auto p = ray_plane(o, Eigen::Vector3d(2.0, 1.0, -0.28), 0.08);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->x(), 2.0, 1e-12);
  EXPECT_NEAR(p->y(), 1.0, 1e-12);
  EXPECT_FALSE(ray_plane(o, Eigen::Vector3d(1.0, 0.0, 0.1), 0.08).has_value());  // looks up
}

TEST(VisualServo, GroundPlaneDepthIsWorseThanBearingFarAway)
{
  const auto C = ground_covariance(3.0, 0.28, 0.004, 0.0);   // looking along +x
  EXPECT_GT(C(0, 0), 50.0 * C(1, 1));                          // radial >> lateral at 3 m
  const auto Cn = ground_covariance(0.3, 0.28, 0.004, 0.0);
  EXPECT_LT(Cn(0, 0), 4.0 * Cn(1, 1));                         // comparable up close
}
