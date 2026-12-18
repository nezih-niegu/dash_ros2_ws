"""Session 5 challenge logic (pure Python): catch the nervous passenger, then
deliver him to the targets while keeping him balanced. Used by the ROS node
passenger_challenge AND by the offline scripts, so both behave identically.

Phases
  WAIT     until the first sway measurement arrives
  CATCH    hold the start point for `catch_time` s (the push happens here)
  TURN     rotate in place to face the next target (balance still active)
  DRIVE    follow a trapezoidal profile along the segment (moving reference)
  HOLD     stay balanced at the target for `dwell` s, then next target
  DONE / FELL

Inner loop (the part you design):  u = v_cmd = v_ref - K [s - s_ref, v - v_ref, theta, theta_dot]
Outer loop (given):                 w = k_psi * heading error (+ cross-track term), saturated
"""
import math

from dashgo_control.control_laws import wrap_angle


class Profile:
    """Trapezoidal position reference s_ref(t) from 0 to L."""

    def __init__(self, L, v_max, a_max):
        self.L, self.v, self.a = L, v_max, a_max
        t_acc = v_max / a_max
        if a_max * t_acc ** 2 > L:  # triangle profile
            t_acc = math.sqrt(L / a_max)
            self.v = a_max * t_acc
        self.t_acc = t_acc
        self.t_flat = (L - a_max * t_acc ** 2) / self.v
        self.T = 2 * t_acc + self.t_flat

    def __call__(self, t):
        a, v, ta, tf = self.a, self.v, self.t_acc, self.t_flat
        if t <= 0:
            return 0.0, 0.0
        if t < ta:
            return 0.5 * a * t * t, a * t
        if t < ta + tf:
            return 0.5 * a * ta * ta + v * (t - ta), v
        if t < self.T:
            td = self.T - t
            return self.L - 0.5 * a * td * td, a * td
        return self.L, 0.0


class PassengerChallenge:
    def __init__(self, targets, balance_law, catch_time=10.0, dwell=3.0,
                 v_ref_max=0.35, a_ref_max=0.15, w_turn_max=0.5, k_psi=1.5, k_cross=1.0,
                 pos_tol=0.15, fall_angle=math.radians(12.0), sway_limit=math.radians(8.0),
                 time_limit=120.0):
        self.targets = list(targets)
        self.law = balance_law          # callable (e_s, e_v, theta, theta_dot) -> du
        self.catch_time, self.dwell = catch_time, dwell
        self.v_ref_max, self.a_ref_max = v_ref_max, a_ref_max
        self.w_turn_max, self.k_psi, self.k_cross = w_turn_max, k_psi, k_cross
        self.pos_tol, self.fall_angle, self.sway_limit = pos_tol, fall_angle, sway_limit
        self.time_limit = time_limit
        self.phase = "WAIT"
        self.t0 = self.t_phase = None
        self.idx = 0
        self.anchor = None      # (x, y) the reference segment starts at
        self.heading = 0.0      # heading of the current segment
        self.profile = None
        self.max_sway = 0.0
        self.sum_sq = 0.0
        self.n = 0
        self.results = []       # (target index, time, position error)
        self.log = []

    # -- helpers ------------------------------------------------------------
    def _enter(self, phase, t):
        self.phase, self.t_phase = phase, t

    def _along(self, pose):
        c, s = math.cos(self.heading), math.sin(self.heading)
        dx, dy = pose[0] - self.anchor[0], pose[1] - self.anchor[1]
        return dx * c + dy * s, -dx * s + dy * c   # along-track, cross-track

    @property
    def finished(self):
        return self.phase in ("DONE", "FELL", "TIMEOUT")

    @property
    def passed(self):
        return (self.phase == "DONE" and self.max_sway <= self.sway_limit
                and all(e <= self.pos_tol for _, _, e in self.results))

    @property
    def rms_sway(self):
        return math.sqrt(self.sum_sq / max(1, self.n))

    # -- main step ----------------------------------------------------------
    def step(self, t, pose, v, theta, theta_dot):
        """Return (v_cmd, w_cmd)."""
        if self.finished:
            return 0.0, 0.0
        if self.t0 is None:
            self.t0 = t
            self.anchor = (pose[0], pose[1])
            self.heading = pose[2]
            self._enter("CATCH", t)
        self.max_sway = max(self.max_sway, abs(theta))
        self.sum_sq += theta * theta
        self.n += 1
        if abs(theta) > self.fall_angle:
            self._enter("FELL", t)
            return 0.0, 0.0
        if t - self.t0 > self.time_limit:
            self._enter("TIMEOUT", t)
            return 0.0, 0.0

        tp = t - self.t_phase
        if self.phase == "TURN":
            self.heading = pose[2]   # while turning, "along-track" = where the robot points
        s, cross = self._along(pose)
        s_ref, v_ref = 0.0, 0.0
        w = self.k_psi * wrap_angle(self.heading - pose[2])

        if self.phase == "CATCH":
            if tp > self.catch_time:
                self._start_turn(t, pose)
        elif self.phase == "TURN":
            err = wrap_angle(self.heading_goal - pose[2])
            w = max(-self.w_turn_max, min(self.w_turn_max, self.k_psi * err))
            s_ref = self.s_hold
            if abs(err) < math.radians(3.0) and tp > 1.0:
                # new segment from the current anchor towards the target
                tx, ty = self.targets[self.idx]
                self.heading = self.heading_goal
                L = math.hypot(tx - self.anchor[0], ty - self.anchor[1])
                self.profile = Profile(L, self.v_ref_max, self.a_ref_max)
                self._enter("DRIVE", t)
        elif self.phase == "DRIVE":
            s_ref, v_ref = self.profile(tp)
            w = self.k_psi * wrap_angle(self.heading - pose[2]) - self.k_cross * cross
            w = max(-self.w_turn_max, min(self.w_turn_max, w))
            if tp > self.profile.T:
                self._enter("HOLD", t)
        elif self.phase == "HOLD":
            s_ref = self.profile.L
            if tp > self.dwell:
                tx, ty = self.targets[self.idx]
                err = math.hypot(tx - pose[0], ty - pose[1])
                self.results.append((self.idx, t - self.t0, err))
                self.idx += 1
                if self.idx >= len(self.targets):
                    self._enter("DONE", t)
                    return 0.0, 0.0
                self._start_turn(t, pose)
                s, cross = self._along(pose)
                s_ref = 0.0

        u = v_ref + self.law(s - s_ref, v - v_ref, theta, theta_dot)
        self.log.append((t - self.t0, self.phase, pose[0], pose[1], pose[2], v, u, w,
                         theta, theta_dot, s - s_ref, v_ref))
        return u, w

    def _start_turn(self, t, pose):
        # turn about where the robot really is (not where it should be): holding a
        # point that is off the robot makes the along-track error swing while turning
        self.anchor = (pose[0], pose[1])
        tx, ty = self.targets[self.idx]
        self.heading_goal = math.atan2(ty - self.anchor[1], tx - self.anchor[0])
        self.s_hold = 0.0
        self._enter("TURN", t)
