// Project 3 tests
#include <gtest/gtest.h>

#include <random>

#include "dashgo_ctrl_lib/kalman.hpp"

using dashgo_ctrl::Kalman;
using dashgo_ctrl::cv_F;
using dashgo_ctrl::cv_Q;

TEST(Kalman, ProcessNoiseOfConstantVelocityModel)
{
  const Eigen::Matrix2d Q = cv_Q(0.1, 3.0);
  EXPECT_NEAR(Q(0, 0), 3.0 * 0.001 / 3.0, 1e-12);
  EXPECT_NEAR(Q(0, 1), 3.0 * 0.01 / 2.0, 1e-12);
  EXPECT_NEAR(Q(1, 0), Q(0, 1), 1e-12);
  EXPECT_NEAR(Q(1, 1), 0.3, 1e-12);
}

TEST(Kalman, EstimatesTheVelocityOfAMovingTarget)
{
  std::mt19937 gen(1);
  std::normal_distribution<double> noise(0.0, 0.05);
  const double dt = 1.0 / 30.0;
  Kalman<2, 1> kf;
  kf.init(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(1.0, 1.0).asDiagonal());
  Eigen::Matrix<double, 1, 2> H(1.0, 0.0);
  Eigen::Matrix<double, 1, 1> R(0.05 * 0.05);
  for (int k = 0; k < 300; ++k) {
    kf.predict(cv_F(dt), cv_Q(dt, 0.01));
    Eigen::Matrix<double, 1, 1> z(1.0 + 0.5 * k * dt + noise(gen));
    kf.update(z, H, R);
  }
  EXPECT_NEAR(kf.x()(1), 0.5, 0.1);  // about 3 sigma of the steady velocity estimate
}

TEST(Kalman, NisMeanEqualsMeasurementDimensionWhenConsistent)
{
  std::mt19937 gen(7);
  const double dt = 0.05, q = 0.5, r = 0.02;
  std::normal_distribution<double> meas(0.0, std::sqrt(r));
  // simulate the true process with exactly the Q the filter assumes
  const Eigen::Matrix2d Q = cv_Q(dt, q);
  const Eigen::Matrix2d L = Q.llt().matrixL();
  std::normal_distribution<double> n01(0.0, 1.0);
  Eigen::Vector2d x(0.0, 0.0);
  Kalman<2, 1> kf;
  kf.init(x, Eigen::Matrix2d::Identity());
  Eigen::Matrix<double, 1, 2> H(1.0, 0.0);
  Eigen::Matrix<double, 1, 1> R(r);
  double sum = 0.0;
  int n = 0;
  for (int k = 0; k < 5000; ++k) {
    x = cv_F(dt) * x + L * Eigen::Vector2d(n01(gen), n01(gen));
    kf.predict(cv_F(dt), Q);
    Eigen::Matrix<double, 1, 1> z(x(0) + meas(gen));
    const double nis = kf.update(z, H, R);
    if (k > 100) {
      sum += nis;
      ++n;
    }
  }
  EXPECT_NEAR(sum / n, 1.0, 0.1);
}

TEST(Kalman, CovarianceStaysSymmetricPositive)
{
  Kalman<2, 1> kf;
  kf.init(Eigen::Vector2d::Zero(), Eigen::Matrix2d::Identity() * 100.0);
  Eigen::Matrix<double, 1, 2> H(1.0, 0.0);
  Eigen::Matrix<double, 1, 1> R(1e-6);
  for (int k = 0; k < 1000; ++k) {
    kf.predict(cv_F(0.01), cv_Q(0.01, 1e-4));
    kf.update(Eigen::Matrix<double, 1, 1>(0.0), H, R);
  }
  EXPECT_NEAR(kf.P()(0, 1), kf.P()(1, 0), 1e-12);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(kf.P());
  EXPECT_GT(es.eigenvalues().minCoeff(), 0.0);
}
