// Project 1: a discrete PID done right.
//
// u = kp*e + ki*∫e dt + kd*d/dt(-y), with
//   * dt measured every call (timers jitter; a missed cycle must not change the gains),
//   * derivative on the measurement, low-pass filtered: kd*s/(tf*s + 1),
//     discretised with backward Euler (no "derivative kick" when the reference jumps),
//   * output limits with conditional-integration anti-windup.
//
// BookPid reproduces br2_tracking::PIDController exactly, so it can be analysed and compared.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace dashgo_ctrl
{

struct PidGains
{
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double tf{0.0};       // derivative filter time constant [s]; 0 = unfiltered
  double u_min{-std::numeric_limits<double>::infinity()};
  double u_max{std::numeric_limits<double>::infinity()};
};

class Pid
{
public:
  explicit Pid(const PidGains & g = PidGains{}) : g_(g) {}

  void set_gains(const PidGains & g) {g_ = g;}
  const PidGains & gains() const {return g_;}

  void reset()
  {
    integral_ = 0.0;
    deriv_ = 0.0;
    u_ = 0.0;
    first_ = true;
  }

  // reference r, measurement y, elapsed time dt [s] since the previous call.
  double update(double r, double y, double dt)
  {
    // TODO(student) [P1]: write this part, the tests tell you what it must do
    (void)r; (void)y; (void)dt; return 0.0;
  }

  double integral() const {return integral_;}
  double derivative() const {return deriv_;}
  double output() const {return u_;}

private:
  PidGains g_;
  double integral_{0.0};
  double deriv_{0.0};
  double y_prev_{0.0};
  double u_{0.0};
  bool first_{true};
};

// The book's controller (br2_tracking/PIDController.cpp), reproduced line by line.
// Note what it really is:
//   * the input is first mapped through a dead zone and a gain (max_out - min_out),
//   * "integral" is int = (int + e) * 2/3: a first-order low-pass filter, pole 2/3, DC gain 2,
//   * "derivative" is e[k] - e[k-1] with no dt,
//   * the time step never appears.
class BookPid
{
public:
  BookPid(double min_ref, double max_ref, double min_output, double max_output)
  : min_ref_(min_ref), max_ref_(max_ref), min_output_(min_output), max_output_(max_output) {}

  void set_pid(double kp, double ki, double kd)
  {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
  }

  double get_output(double ref)
  {
    double output = 0.0;
    const double direction = ref != 0.0 ? ref / std::fabs(ref) : 0.0;
    if (std::fabs(ref) < min_ref_) {
      output = 0.0;
    } else if (std::fabs(ref) > max_ref_) {
      output = direction * max_output_;
    } else {
      output = direction * min_output_ + ref * (max_output_ - min_output_);
    }
    int_error_ = (int_error_ + output) * 2.0 / 3.0;
    const double deriv_error = output - prev_error_;
    prev_error_ = output;
    output = kp_ * output + ki_ * int_error_ + kd_ * deriv_error;
    return std::clamp(output, -max_output_, max_output_);
  }

private:
  double min_ref_, max_ref_, min_output_, max_output_;
  double kp_{0.41}, ki_{0.06}, kd_{0.53};
  double int_error_{0.0}, prev_error_{0.0};
};

}  // namespace dashgo_ctrl
