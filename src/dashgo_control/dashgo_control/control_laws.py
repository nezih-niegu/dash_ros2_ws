"""Pure-Python control laws for a differential-drive robot (no ROS imports).

All controllers take the pose (x, y, theta) and a goal and return (v, w).
Keep the maths here and the ROS plumbing in the nodes: this file can be unit
tested with pytest and reused offline to predict the expected response.
"""
import math


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(u, lim):
    return max(-lim, min(lim, u))


def saturate_twist(v, w, v_max, w_max):
    """Scale (v, w) together so that the curvature w/v is preserved."""
    s = max(abs(v) / v_max if v_max > 0 else 0.0,
            abs(w) / w_max if w_max > 0 else 0.0, 1.0)
    return v / s, w / s


# ---------------------------------------------------------------------------
# Session 2: proportional go-to-goal (position only)
# ---------------------------------------------------------------------------
def go_to_goal(pose, goal_xy, kv=0.5, kw=1.5, v_max=0.5, w_max=1.5):
    """Classic 'turn towards the goal and drive' P controller.

    e_d     = distance to goal
    e_theta = wrap(atan2(dy, dx) - theta)
    v = kv * e_d * cos(e_theta)  (never negative: the robot does not reverse)
    w = kw * e_theta
    Returns (v, w, e_d, e_theta).
    """
    x, y, th = pose
    dx, dy = goal_xy[0] - x, goal_xy[1] - y
    e_d = math.hypot(dx, dy)
    e_th = wrap_angle(math.atan2(dy, dx) - th)
    v = max(0.0, kv * e_d * math.cos(e_th))
    w = kw * e_th
    v, w = saturate_twist(v, w, v_max, w_max)
    return v, w, e_d, e_th


# ---------------------------------------------------------------------------
# Session 4: Lyapunov-based controllers in polar coordinates
# ---------------------------------------------------------------------------
def polar_errors(pose, goal):
    """Polar error coordinates (rho, alpha, beta) w.r.t. goal (xg, yg, thg).

    rho   = distance to the goal
    alpha = bearing of the goal seen from the robot  (lambda - theta)
    beta  = line-of-sight angle measured from the goal heading (lambda - thg)
    Dynamics (the derivation is in the Session 4 guide):
       rho_dot   = -v cos(alpha)
       alpha_dot =  v sin(alpha)/rho - w
       beta_dot  =  v sin(alpha)/rho
    """
    x, y, th = pose
    xg, yg = goal[0], goal[1]
    thg = goal[2] if len(goal) > 2 else 0.0
    dx, dy = xg - x, yg - y
    rho = math.hypot(dx, dy)
    lam = math.atan2(dy, dx)
    return rho, wrap_angle(lam - th), wrap_angle(lam - thg)


def _sinc_cos(a):
    """sin(a)cos(a)/a, continuous at a = 0."""
    return 1.0 if abs(a) < 1e-6 else math.sin(a) * math.cos(a) / a


def lyapunov_point(pose, goal, k_rho=0.4, k_alpha=1.2, v_max=0.5, w_max=1.5):
    """Point stabilisation.  V = 1/2 rho^2 + 1/2 alpha^2.

    v = k_rho rho cos(alpha)
    w = k_alpha alpha + k_rho sin(alpha) cos(alpha)
    =>  V_dot = -k_rho rho^2 cos^2(alpha) - k_alpha alpha^2 <= 0
    Returns (v, w, V, V_dot_predicted, rho, alpha).
    """
    rho, alpha, _ = polar_errors(pose, goal)
    v = k_rho * rho * math.cos(alpha)
    w = k_alpha * alpha + k_rho * math.sin(alpha) * math.cos(alpha)
    V = 0.5 * rho ** 2 + 0.5 * alpha ** 2
    Vdot = -k_rho * rho ** 2 * math.cos(alpha) ** 2 - k_alpha * alpha ** 2
    v, w = saturate_twist(v, w, v_max, w_max)
    return v, w, V, Vdot, rho, alpha


def lyapunov_pose(pose, goal, k1=0.4, k2=1.5, h=1.0, v_max=0.5, w_max=1.5):
    """Pose (position + heading) stabilisation, Aicardi-type law.

    V = 1/2 rho^2 + 1/2 (alpha^2 + h beta^2)
    v = k1 rho cos(alpha)
    w = k2 alpha + k1 (sin(alpha) cos(alpha) / alpha) (alpha + h beta)
    =>  V_dot = -k1 cos^2(alpha) rho^2 - k2 alpha^2 <= 0
    (V_dot is only negative SEMI-definite; Barbalat's lemma / LaSalle gives
     convergence of rho and alpha, and then beta -> 0 as well.)
    Returns (v, w, V, V_dot_predicted, rho, alpha, beta).
    """
    rho, alpha, beta = polar_errors(pose, goal)
    v = k1 * rho * math.cos(alpha)
    w = k2 * alpha + k1 * _sinc_cos(alpha) * (alpha + h * beta)
    V = 0.5 * rho ** 2 + 0.5 * (alpha ** 2 + h * beta ** 2)
    Vdot = -k1 * math.cos(alpha) ** 2 * rho ** 2 - k2 * alpha ** 2
    v, w = saturate_twist(v, w, v_max, w_max)
    return v, w, V, Vdot, rho, alpha, beta


def naive_point(pose, goal, k_rho=0.4, k_alpha=1.2, v_max=0.5, w_max=1.5):
    """A 'looks reasonable' law WITHOUT a Lyapunov guarantee (for comparison).

    v = k_rho rho          (drives forward even when the goal is behind!)
    w = k_alpha alpha
    Returns (v, w, V) with the same V as lyapunov_point.
    """
    rho, alpha, _ = polar_errors(pose, goal)
    v, w = saturate_twist(k_rho * rho, k_alpha * alpha, v_max, w_max)
    return v, w, 0.5 * rho ** 2 + 0.5 * alpha ** 2
