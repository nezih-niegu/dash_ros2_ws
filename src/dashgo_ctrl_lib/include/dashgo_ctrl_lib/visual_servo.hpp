// Capstone (P8): visual servoing of a differential-drive robot towards an object on the floor.
//
// Features of a fixed object seen from the robot (both measurable from the camera):
//   rho  : horizontal distance to the object                      (from the image: size or ground plane)
//   beta : bearing of the object in base_link, left positive      (pan joint + angle in the image)
// Unicycle kinematics of these features (object fixed, robot moving at v, w):
//   rho'  = -v cos(beta)
//   beta' = -w + v sin(beta) / rho
// Law (e = rho - d*, d* = stand-off distance):
//   v = k_rho e cos(beta)
//   w = k_beta beta + v sin(beta) / rho          (the second term cancels the drift of beta)
// Lyapunov function V = 1/2 e^2 + 1/2 beta^2:
//   V' = e rho' + beta beta' = -k_rho e^2 cos^2(beta) - k_beta beta^2 <= 0
// Saturation scales v and w by the same factor s >= 1: V' becomes (-k_rho e^2 cos^2 - k_beta beta^2)/s
// plus a cross term that vanishes when the scale is applied to both, so V still decreases.
//
// IBVS: rho and beta come straight from the image (+ pan joint) every frame.
// PBVS: rho and beta come from the object's position estimated in odom and the robot's pose.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include <Eigen/Dense>

#include "dashgo_ctrl_lib/geometry.hpp"

namespace dashgo_ctrl
{

struct ServoParams
{
  double k_rho{0.6};      // [1/s]
  double k_beta{1.5};     // [1/s]
  double standoff{0.6};   // d* [m]
  double v_max{0.3};
  double w_max{1.0};
  double rho_min{0.1};    // floor for 1/rho
};

inline Twist2 servo_law(double rho, double beta, const ServoParams & p)
{
  Twist2 t;
  // TODO(student) [P8]: write this part, the tests tell you what it must do
  (void)rho; (void)beta; (void)p;
  return t;
}

inline double servo_lyapunov(double rho, double beta, const ServoParams & p)
{
  const double e = rho - p.standoff;
  return 0.5 * e * e + 0.5 * beta * beta;
}

// Pinhole: a sphere of radius r at depth Z has an apparent diameter of 2 f r / Z pixels.
inline double depth_from_size(double size_px, double f, double radius)
{
  return size_px > 1e-6 ? 2.0 * f * radius / size_px : std::numeric_limits<double>::infinity();
}

// Intersection of the ray o + t d (t > 0) with the horizontal plane z = z0.
inline std::optional<Eigen::Vector3d> ray_plane(
  const Eigen::Vector3d & o, const Eigen::Vector3d & d, double z0)
{
  // TODO(student) [P8]: write this part, the tests tell you what it must do
  (void)o; (void)d; (void)z0; return std::nullopt;
}

// Covariance of a ground-plane point seen at horizontal distance rho, from a camera at height h
// above the plane, with an angular noise sigma [rad], at world bearing psi.
//   lateral: rho' = sqrt(rho^2 + h^2) * sigma      (a pixel subtends that much sideways)
//   radial : rho = h / tan(phi)  ->  |d rho / d phi| = (rho^2 + h^2) / h
// The radial error grows like rho^2: far objects are badly localised in depth.
inline Eigen::Matrix2d ground_covariance(double rho, double h, double sigma, double psi)
{
  const double sl = std::sqrt(rho * rho + h * h) * sigma;
  const double sr = (rho * rho + h * h) / std::max(h, 1e-3) * sigma;
  Eigen::Matrix2d R;
  R << std::cos(psi), -std::sin(psi), std::sin(psi), std::cos(psi);
  return R * Eigen::Vector2d(sr * sr, sl * sl).asDiagonal() * R.transpose();
}

}  // namespace dashgo_ctrl
