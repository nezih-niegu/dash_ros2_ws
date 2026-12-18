// From a pixel to a bearing the head can track (Projects 1 and 4).
//
// Pinhole camera, optical frame (z forward, x right, y down):
//     ray_optical = ((u - cx)/fx, (v - cy)/fy, 1)
// Rotate it into head_base (x forward, y left, z up) with the camera orientation *at the
// instant the image was taken*, then
//     pan  = atan2(y, x)                 (left positive, like head_pan_joint)
//     tilt = atan2(-z, sqrt(x^2 + y^2))  (down positive, like head_tilt_joint)
// The target is centred when this bearing equals the joint angles, so the bearing is the
// reference r and the joint angles are the measurement y of the PID.
#pragma once

#include <cmath>

#include <Eigen/Dense>

namespace dashgo_head
{

struct Bearing
{
  double pan{0.0};
  double tilt{0.0};
};

struct Intrinsics
{
  double fx{554.26}, fy{554.26}, cx{320.0}, cy{240.0};
};

inline Eigen::Vector3d pixel_ray(double u, double v, const Intrinsics & k)
{
  return {(u - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0};
}

inline Bearing ray_to_bearing(const Eigen::Vector3d & d)
{
  return {std::atan2(d.y(), d.x()), std::atan2(-d.z(), std::hypot(d.x(), d.y()))};
}

// q_base_cam: orientation of the optical frame in head_base (tf2 lookup head_base <- optical)
inline Bearing pixel_to_bearing(
  double u, double v, const Intrinsics & k, const Eigen::Quaterniond & q_base_cam)
{
  return ray_to_bearing(q_base_cam * pixel_ray(u, v, k));
}

// The book's input: pixel offset normalised to [-1, 1] (no angles, no intrinsics).
inline double book_normalised(double pixel, double size)
{
  return (pixel / size) * 2.0 - 1.0;
}

}  // namespace dashgo_head
