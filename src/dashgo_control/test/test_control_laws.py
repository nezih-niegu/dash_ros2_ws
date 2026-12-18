"""Unit tests of the control laws: the Lyapunov function must not increase
along closed-loop trajectories (small Ts, away from the rho = 0 singularity)."""
import math

import pytest

from dashgo_control.control_laws import go_to_goal, lyapunov_point, lyapunov_pose, wrap_angle


def step(s, v, w, dt):
    x, y, th = s
    return (x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, wrap_angle(th + w * dt))


@pytest.mark.parametrize("goal", [(2.0, 1.0, 1.57), (-1.0, 1.0, 0.0), (0.0, -1.5, 3.1)])
def test_pose_controller_converges_and_V_decreases(goal):
    s, dt, V_prev = (0.0, 0.0, 0.0), 0.005, None
    for _ in range(int(60 / dt)):
        v, w, V, Vdot, rho, a, b = lyapunov_pose(s, goal, k1=0.5, k2=2.0, v_max=10, w_max=10)
        # near rho = 0 the term v*sin(alpha)/rho becomes stiff and the DISCRETE
        # update can make V wiggle: we only demand monotonic decrease away from it
        if V_prev is not None and rho > 0.05:
            assert V <= V_prev + 1e-6
        assert Vdot <= 1e-12
        V_prev = V
        s = step(s, v, w, dt)
    assert math.hypot(goal[0] - s[0], goal[1] - s[1]) < 0.02


def test_point_controller_V_dot_formula():
    v, w, V, Vdot, rho, alpha = lyapunov_point((0, 0, 0), (1.0, 1.0), 0.4, 1.2, 10, 10)
    assert Vdot == pytest.approx(-0.4 * rho ** 2 * math.cos(alpha) ** 2 - 1.2 * alpha ** 2)


def test_go_to_goal_never_reverses():
    v, *_ = go_to_goal((0, 0, 0), (-1.0, 0.0))
    assert v == 0.0
