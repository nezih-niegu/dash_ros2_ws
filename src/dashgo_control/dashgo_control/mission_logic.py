"""Pure-Python state machine of the Session 5 delivery mission (no ROS imports).

For every waypoint (x, y, theta):
  1. drive with the Lyapunov pose controller;
  2. the parcel is DELIVERED when the robot has stayed inside the tolerance
     AND practically stopped (|v| < 2 cm/s, |w| < 0.05 rad/s) for `dwell` s;
  3. leaving the tolerance before that (overshoot, oscillation) resets the
     dwell timer and counts as a "re-approach".
The Lyapunov check: V must not increase between samples while rho > rho_check
(close to rho = 0 the polar coordinates are singular, see Session 4).
Passenger balance: the lean of the standing person (sway joints) must stay
below `sway_limit`; above `fall_angle` the passenger falls and the run ends.
"""
import math

from dashgo_control.control_laws import lyapunov_pose, wrap_angle


class MissionLogic:
    def __init__(self, goals, k1=0.5, k2=2.0, h=1.0, v_max=0.5, w_max=1.5,
                 pos_tol=0.03, ang_tol=math.radians(3.0), dwell=1.0,
                 time_limit=60.0, rho_check=0.05, sway_limit=math.radians(5.0),
                 fall_angle=math.radians(10.0)):
        self.goals = list(goals)
        self.k1, self.k2, self.h = k1, k2, h
        self.v_max, self.w_max = v_max, w_max
        self.pos_tol, self.ang_tol, self.dwell = pos_tol, ang_tol, dwell
        self.time_limit, self.rho_check = time_limit, rho_check
        self.idx = 0
        self.t0 = None
        self.t_goal = None
        self.t_inside = None
        self.V_prev = None
        self.checked = 0
        self.violations = 0
        self.reapproaches = 0
        self.was_inside = False
        self.results = []      # (idx, time_to_deliver, pos_err, heading_err_deg, reapproaches)
        self.finished = False
        self.success = False
        self.last = {}
        self.sway_limit, self.fall_angle = sway_limit, fall_angle
        self.max_pitch = self.max_roll = 0.0
        self.fell = False

    def balance(self, pitch, roll):
        """Feed the passenger lean [rad]; ends the run if the person falls."""
        self.max_pitch = max(self.max_pitch, abs(pitch))
        self.max_roll = max(self.max_roll, abs(roll))
        if max(abs(pitch), abs(roll)) > self.fall_angle and not self.finished:
            self.fell = True
            self.finished, self.success = True, False

    @property
    def max_sway(self):
        return max(self.max_pitch, self.max_roll)

    def step(self, t, pose, v_meas, w_meas):
        """Return the command (v, w) for this sample."""
        if self.finished:
            return 0.0, 0.0
        if self.t0 is None:
            self.t0 = self.t_goal = t
        goal = self.goals[self.idx]
        v, w, V, Vdot, rho, alpha, beta = lyapunov_pose(
            pose, goal, self.k1, self.k2, self.h, self.v_max, self.w_max)
        if rho > self.rho_check:
            if self.V_prev is not None:
                self.checked += 1
                if V > self.V_prev + 1e-6:
                    self.violations += 1
            self.V_prev = V
        e_th = wrap_angle(pose[2] - goal[2])
        inside = rho < self.pos_tol and abs(e_th) < self.ang_tol
        stopped = abs(v_meas) < 0.02 and abs(w_meas) < 0.05
        if self.was_inside and not inside:
            self.reapproaches += 1
        self.was_inside = inside
        self.last = dict(V=V, rho=rho, e_th=e_th, inside=inside, v=v, w=w)

        if inside and stopped:
            if self.t_inside is None:
                self.t_inside = t
            if t - self.t_inside >= self.dwell:
                self.results.append((self.idx, t - self.t_goal, rho, math.degrees(e_th),
                                     self.reapproaches))
                self.idx += 1
                self.t_goal, self.t_inside, self.V_prev = t, None, None
                self.reapproaches, self.was_inside = 0, False
                if self.idx >= len(self.goals):
                    self.finished, self.success = True, True
                return 0.0, 0.0
        else:
            self.t_inside = None
        if t - self.t0 > self.time_limit:
            self.finished, self.success = True, False
            return 0.0, 0.0
        return v, w

    @property
    def violation_ratio(self):
        return self.violations / max(1, self.checked)

    @property
    def passed(self):
        return (self.success and self.violation_ratio < 0.02 and not self.fell
                and self.max_sway <= self.sway_limit)
