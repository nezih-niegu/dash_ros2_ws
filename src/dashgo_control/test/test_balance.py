"""Unit tests of the Session 5 design tools (dashgo_control/balance.py)."""
import numpy as np

from dashgo_control.balance import continuous_model, design, expm, zoh
from dashgo_control.challenge_logic import Profile


def test_expm_matches_scalar_exponential():
    assert np.allclose(expm(np.array([[-2.0]])), np.exp(-2.0))


def test_open_loop_unstable_closed_loop_stable():
    d = design(lam=1.86, b=0.882, tau=0.08, Ts=0.01)
    assert np.max(np.abs(d["open_loop"])) > 1.0       # the passenger falls alone
    assert np.max(np.abs(d["poles"])) < 1.0           # the robot keeps him up


def test_forward_lean_means_drive_forward():
    K = design()["K"]
    assert -K[2] > 0          # du = -K z: theta > 0 must give du > 0


def test_zoh_of_integrator():
    A, B = np.zeros((1, 1)), np.ones((1, 1))
    Ad, Bd = zoh(A, B, 0.1)
    assert np.allclose(Ad, 1.0) and np.allclose(Bd, 0.1)


def test_model_shapes():
    A, B = continuous_model(1.86, 0.882, 0.08)
    assert A.shape == (4, 4) and B.shape == (4, 1)


def test_trapezoid_profile_reaches_the_end():
    p = Profile(2.0, 0.35, 0.15)
    s, v = p(p.T + 1.0)
    assert abs(s - 2.0) < 1e-9 and v == 0.0
