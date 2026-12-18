// Project 3: a linear Kalman filter and the constant-velocity model.
//
//   predict:  x = F x,            P = F P F' + Q
//   update:   S = H P H' + R,     K = P H' S^-1
//             x = x + K (z - H x),  P = (I - K H) P (I - K H)' + K R K'   (Joseph form)
//
// update() returns the normalised innovation squared NIS = nu' S^-1 nu. For a consistent
// filter its mean equals the measurement dimension M (chi-square with M degrees of freedom).
#pragma once

#include <Eigen/Dense>

namespace dashgo_ctrl
{

template<int N, int M>
class Kalman
{
public:
  using Vn = Eigen::Matrix<double, N, 1>;
  using Vm = Eigen::Matrix<double, M, 1>;
  using Mnn = Eigen::Matrix<double, N, N>;
  using Mmm = Eigen::Matrix<double, M, M>;
  using Mmn = Eigen::Matrix<double, M, N>;

  void init(const Vn & x0, const Mnn & P0)
  {
    x_ = x0;
    P_ = P0;
    initialised_ = true;
  }

  bool initialised() const {return initialised_;}

  void predict(const Mnn & F, const Mnn & Q)
  {
    // TODO(student) [P3]: write this part, the tests tell you what it must do
    (void)F; (void)Q;
  }

  double update(const Vm & z, const Mmn & H, const Mmm & R)
  {
    // TODO(student) [P3]: write this part, the tests tell you what it must do
    (void)z; (void)H; (void)R; return 0.0;
  }

  const Vn & x() const {return x_;}
  const Mnn & P() const {return P_;}

private:
  Vn x_{Vn::Zero()};
  Mnn P_{Mnn::Identity()};
  bool initialised_{false};
};

// Constant-velocity model for one coordinate, state [position, velocity].
// Q comes from white acceleration noise of spectral density q [unit^2/s^3]:
//   Q = q * [dt^3/3  dt^2/2 ; dt^2/2  dt]
inline Eigen::Matrix2d cv_F(double dt)
{
  Eigen::Matrix2d F;
  F << 1.0, dt, 0.0, 1.0;
  return F;
}

inline Eigen::Matrix2d cv_Q(double dt, double q)
{
  // TODO(student) [P3]: write this part, the tests tell you what it must do
  (void)dt; (void)q; return Eigen::Matrix2d::Zero();
}

}  // namespace dashgo_ctrl
