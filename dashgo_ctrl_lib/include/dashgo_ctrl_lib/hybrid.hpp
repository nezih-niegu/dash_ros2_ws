// Project 6: pieces of a hybrid controller.
//
// Hysteresis: a guard with two thresholds. "near" becomes true below `on` and false only
// above `off` (off > on). With one threshold, sensor noise around it toggles the state every
// cycle (chattering); the band must be wider than the noise.
//
// TurnController: closed-loop turning. The book turns for a fixed 2 s at 0.3 rad/s and hopes for
// 0.6 rad; this turns to an angle measured by odometry, and is done only after the error has
// stayed inside the tolerance for a dwell time.
#pragma once

#include <algorithm>
#include <cmath>

#include "dashgo_ctrl_lib/geometry.hpp"

namespace dashgo_ctrl
{

class Hysteresis
{
public:
  Hysteresis(double on, double off) : on_(on), off_(off) {}

  // value: e.g. the front distance. Returns true while "near".
  bool update(double value)
  {
    // TODO(student) [P6]: write this part, the tests tell you what it must do
    active_ = value < on_; return active_;
  }

  bool active() const {return active_;}
  void reset() {active_ = false;}

private:
  double on_, off_;
  bool active_{false};
};

class TurnController
{
public:
  TurnController(double k, double w_max, double tol, double dwell)
  : k_(k), w_max_(w_max), tol_(tol), dwell_(dwell) {}

  void start(double yaw_now, double delta)
  {
    target_ = wrap(yaw_now + delta);
    inside_ = 0.0;
    done_ = false;
  }

  // yaw: odometry heading; dt: time since the last call. Returns the angular command.
  double update(double yaw, double dt)
  {
    // TODO(student) [P6]: write this part, the tests tell you what it must do
    (void)yaw; (void)dt; return 0.0;
  }

  bool done() const {return done_;}
  double target() const {return target_;}

private:
  double k_, w_max_, tol_, dwell_;
  double target_{0.0}, inside_{0.0};
  bool done_{false};
};

}  // namespace dashgo_ctrl
