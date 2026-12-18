// Project 1 tests: run with  colcon test --packages-select dashgo_ctrl_lib
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "dashgo_ctrl_lib/pid.hpp"

using dashgo_ctrl::BookPid;
using dashgo_ctrl::Pid;
using dashgo_ctrl::PidGains;

// plant: y' = u (the pan joint commanded in velocity), forward Euler
static double run_integrator(Pid & pid, double (*ref)(double), double T, double dt, double * max_y)
{
  double y = 0.0;
  *max_y = 0.0;
  for (double t = 0.0; t < T; t += dt) {
    const double u = pid.update(ref(t), y, dt);
    y += u * dt;
    *max_y = std::max(*max_y, y);
  }
  return ref(T) - y;
}

static double step(double) {return 1.0;}
static double ramp(double t) {return 0.5 * t;}

TEST(Pid, ProportionalOnIntegratorReachesStep)
{
  Pid pid({2.0, 0.0, 0.0, 0.0});
  double ymax;
  EXPECT_NEAR(run_integrator(pid, step, 5.0, 0.01, &ymax), 0.0, 1e-3);
  EXPECT_LE(ymax, 1.0 + 1e-9);  // first-order closed loop: no overshoot
}

TEST(Pid, IntegralRemovesRampError)
{
  double ymax;
  Pid p_only({2.0, 0.0, 0.0, 0.0});
  EXPECT_NEAR(run_integrator(p_only, ramp, 20.0, 0.01, &ymax), 0.25, 0.01);  // = rate / kp
  Pid pi({2.0, 1.0, 0.0, 0.0});
  EXPECT_NEAR(run_integrator(pi, ramp, 20.0, 0.01, &ymax), 0.0, 0.01);
}

TEST(Pid, NoDerivativeKickOnReferenceStep)
{
  Pid pid({1.0, 0.0, 5.0, 0.05});
  pid.update(0.0, 0.0, 0.01);
  const double u = pid.update(1.0, 0.0, 0.01);  // reference jumps, measurement does not
  EXPECT_DOUBLE_EQ(u, 1.0);                     // only kp * e
}

TEST(Pid, DerivativeIsFilteredAndUsesDt)
{
  // y = ramp of slope 1: the filtered derivative of -y must settle to -kd, whatever dt is
  for (double dt : {0.001, 0.01, 0.05}) {
    Pid pid({0.0, 0.0, 2.0, 0.02});
    double u = 0.0;
    for (int k = 0; k <= static_cast<int>(1.0 / dt); ++k) {
      u = pid.update(0.0, k * dt, dt);
    }
    EXPECT_NEAR(u, -2.0, 1e-3) << "dt = " << dt;
  }
}

TEST(Pid, AntiWindupLimitsOvershoot)
{
  PidGains g{2.0, 1.0, 0.0, 0.0, -0.2, 0.2};
  Pid pid(g);
  double ymax;
  run_integrator(pid, step, 30.0, 0.01, &ymax);

  // the same PI without anti-windup
  double y = 0.0, i = 0.0, ymax_naive = 0.0;
  for (double t = 0.0; t < 30.0; t += 0.01) {
    const double e = 1.0 - y;
    i += g.ki * e * 0.01;
    const double u = std::clamp(g.kp * e + i, g.u_min, g.u_max);
    y += u * 0.01;
    ymax_naive = std::max(ymax_naive, y);
  }
  EXPECT_LT(ymax - 1.0, 0.05);
  EXPECT_GT(ymax_naive - 1.0, 0.5);
}

TEST(Pid, BadDtHoldsTheLastOutput)
{
  Pid pid({1.0, 0.0, 0.0, 0.0});
  const double u = pid.update(1.0, 0.0, 0.01);
  EXPECT_DOUBLE_EQ(pid.update(5.0, 0.0, 0.0), u);
  EXPECT_DOUBLE_EQ(pid.update(5.0, 0.0, -0.01), u);
  EXPECT_DOUBLE_EQ(pid.update(5.0, 0.0, std::nan("")), u);
}

TEST(BookPid, ItsIntegralIsALowPassFilterWithGainTwo)
{
  BookPid pid(0.0, 1.0, 0.0, 1.0);
  pid.set_pid(0.0, 1.0, 0.0);  // integral term only
  double u = 0.0;
  for (int k = 0; k < 50; ++k) {
    u = pid.get_output(0.3);
  }
  EXPECT_NEAR(u, 0.6, 1e-9);  // it stops growing: no integral action
}
