#include <gtest/gtest.h>

#include <cmath>

#include "dashgo_head/bearing.hpp"

using namespace dashgo_head;

// optical frame of a camera looking along +x of head_base, rotated by pan and tilt
static Eigen::Quaterniond camera(double pan, double tilt)
{
  const Eigen::Quaterniond optical =
    Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitX());
  return Eigen::AngleAxisd(pan, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(tilt, Eigen::Vector3d::UnitY()) * optical;
}

TEST(Bearing, ImageCentreIsTheCameraAxis)
{
  Intrinsics k;
  for (double pan : {-1.0, 0.0, 0.7}) {
    for (double tilt : {-0.5, 0.0, 0.3}) {
      const auto b = pixel_to_bearing(k.cx, k.cy, k, camera(pan, tilt));
      EXPECT_NEAR(b.pan, pan, 1e-9);
      EXPECT_NEAR(b.tilt, tilt, 1e-9);
    }
  }
}

TEST(Bearing, RightOfCentreMeansNegativePan)
{
  Intrinsics k;
  const auto b = pixel_to_bearing(k.cx + k.fx * std::tan(0.2), k.cy, k, camera(0.0, 0.0));
  EXPECT_NEAR(b.pan, -0.2, 1e-9);
}

TEST(Bearing, BelowCentreMeansPositiveTilt)
{
  Intrinsics k;
  const auto b = pixel_to_bearing(k.cx, k.cy + k.fy * std::tan(0.1), k, camera(0.0, 0.0));
  EXPECT_NEAR(b.tilt, 0.1, 1e-9);
}

TEST(Bearing, BookNormalisationIsNotAnAngle)
{
  // 60 deg field of view: the image edge is 0.524 rad away, the book calls it 1.0
  Intrinsics k;
  EXPECT_NEAR(book_normalised(640.0, 640.0), 1.0, 1e-12);
  EXPECT_NEAR(std::atan((640.0 - k.cx) / k.fx), 0.5236, 1e-4);
}
