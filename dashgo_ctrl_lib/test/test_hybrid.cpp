// Project 6 tests
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "dashgo_ctrl_lib/hybrid.hpp"

using namespace dashgo_ctrl;

TEST(Hysteresis, NoChatteringAroundTheThreshold)
{
  std::mt19937 gen(3);
  std::normal_distribution<double> noise(0.0, 0.02);
  Hysteresis band(0.9, 1.1), single(1.0, 1.0);  // band = +-5 sigma
  int toggles_band = 0, toggles_single = 0;
  bool pb = false, ps = false;
  for (int k = 0; k < 1000; ++k) {
    const double d = 1.0 + noise(gen);
    const bool b = band.update(d), s = single.update(d);
    toggles_band += b != pb;
    toggles_single += s != ps;
    pb = b;
    ps = s;
  }
  EXPECT_LE(toggles_band, 1);
  EXPECT_GT(toggles_single, 100);
}

TEST(TurnController, TurnsAQuarterAndWaitsForTheDwell)
{
  TurnController turn(2.0, 0.8, 0.02, 0.3);
  double yaw = 0.0, t = 0.0;
  turn.start(yaw, M_PI / 2.0);
  while (!turn.done() && t < 10.0) {
    yaw += turn.update(yaw, 0.01) * 0.01;
    t += 0.01;
  }
  EXPECT_TRUE(turn.done());
  EXPECT_NEAR(yaw, M_PI / 2.0, 0.02);
  EXPECT_GT(t, 0.3);
}

TEST(TurnController, ShortestWayAcrossPi)
{
  TurnController turn(2.0, 0.8, 0.02, 0.1);
  turn.start(3.0, 0.5);                 // target wraps to about -2.78 rad
  EXPECT_GT(turn.update(3.0, 0.01), 0.0);  // keep turning left, not 5.8 rad right
}
