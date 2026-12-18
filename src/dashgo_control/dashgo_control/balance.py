"""Session 5: balancing a standing passenger with the Dashgo (pure Python + numpy).

The passenger is an inverted pendulum standing on the robot (a "cart-pole"):

    theta_ddot = lam^2 theta - d theta_dot - b a          a = robot acceleration
    lam^2 = (m g h - K) / I > 0  -> the person alone FALLS (time constant 1/lam)
    b     = m h / I              -> accelerating forward makes the person lean back

The diff_drive_controller does not take an acceleration but a VELOCITY command
u = v_cmd; the wheels follow it with a lag tau:   v_dot = (u - v) / tau.
State  z = [e_s, v, theta, theta_dot]   (e_s = signed distance past the target)

    e_s_dot       = v
    v_dot         = (u - v)/tau
    theta_ddot    = lam^2 theta - d theta_dot - (b/tau)(u - v)

Design recipe used in the course:
  1. identify lam (free fall), tau (velocity step) and b from the passenger data;
  2. discretise with ZOH at the controller period Ts (Session 3);
  3. LQR: u_k = -K z_k.  The Riccati solution P gives V(z) = z' P z, a Lyapunov
     function of the closed loop: V_{k+1} - V_k = -z'(Q + K'RK)z < 0 (Session 4).
"""
import math

import numpy as np


def expm(M):
    """Matrix exponential (scaling and squaring + Taylor), numpy only."""
    n = max(0, int(math.ceil(math.log2(max(np.linalg.norm(M, 1), 1e-12)))) + 1)
    A = M / (2 ** n)
    E = np.eye(M.shape[0])
    term = np.eye(M.shape[0])
    for k in range(1, 20):
        term = term @ A / k
        E = E + term
    for _ in range(n):
        E = E @ E
    return E


def continuous_model(lam, b, tau, d=0.0):
    A = np.array([[0.0, 1.0, 0.0, 0.0],
                  [0.0, -1.0 / tau, 0.0, 0.0],
                  [0.0, 0.0, 0.0, 1.0],
                  [0.0, b / tau, lam ** 2, -d]])
    B = np.array([[0.0], [1.0 / tau], [0.0], [-b / tau]])
    return A, B


def zoh(A, B, Ts):
    """Exact ZOH discretisation: [[Ad, Bd], [0, I]] = expm([[A, B], [0, 0]] Ts)."""
    n, m = B.shape
    M = np.zeros((n + m, n + m))
    M[:n, :n], M[:n, n:] = A, B
    E = expm(M * Ts)
    return E[:n, :n], E[:n, n:]


def dlqr(Ad, Bd, Q, R, iters=5000, tol=1e-10):
    """Discrete LQR by iterating the Riccati equation. Returns (K, P)."""
    P = Q.copy()
    for _ in range(iters):
        S = R + Bd.T @ P @ Bd
        K = np.linalg.solve(S, Bd.T @ P @ Ad)
        Pn = Q + Ad.T @ P @ (Ad - Bd @ K)
        if np.max(np.abs(Pn - P)) < tol * max(1.0, np.max(np.abs(P))):
            P = Pn
            break
        P = Pn
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    return K, P


def design(lam=1.64, b=0.88, tau=0.08, d=0.0, Ts=0.01,
           q=(4.0, 1.0, 400.0, 10.0), r=2.0, q_int=None):
    """Full design: returns dict(K, P, Ad, Bd, poles).

    q_int: weight of the INTEGRAL of the position error (LQI). The state becomes
    [int(e_s), e_s, v, theta, theta_dot] and K has 5 entries. Integral action
    removes the steady offset caused by a constant lean bias of the passenger.
    """
    A, B = continuous_model(lam, b, tau, d)
    if q_int is not None:
        A = np.block([[np.zeros((1, 1)), np.array([[1.0, 0.0, 0.0, 0.0]])],
                      [np.zeros((4, 1)), A]])
        B = np.vstack([[0.0], B])
        q = (q_int,) + tuple(q)
    Ad, Bd = zoh(A, B, Ts)
    K, P = dlqr(Ad, Bd, np.diag(q), np.array([[r]]))
    poles = np.linalg.eigvals(Ad - Bd @ K)
    return dict(K=K.ravel(), P=P, Ad=Ad, Bd=Bd, poles=poles,
                open_loop=np.linalg.eigvals(Ad))


class BalanceController:
    """u = v_cmd = -K z, plus a reference governor on the position error.

    The governor clips e_s to +-e_max so a far target becomes a gentle lean
    request instead of a huge initial command (keeps the person inside the
    region where the linear model is valid).
    """

    def __init__(self, K, e_max=0.35, v_max=0.6):
        self.K = np.asarray(K, dtype=float).ravel()
        self.e_max, self.v_max = e_max, v_max

    def __call__(self, e_s, v, theta, theta_dot):
        e = max(-self.e_max, min(self.e_max, e_s))
        z = np.array([e, v, theta, theta_dot])
        u = -float(self.K @ z)
        return max(-self.v_max, min(self.v_max, u))


def lyapunov_value(P, z):
    z = np.asarray(z, dtype=float)
    return float(z @ P @ z)


def identify_fall_rate(t, theta, lo=math.radians(0.5), hi=math.radians(8.0)):
    """Fit theta ~ A exp(lam t) on the free-fall data between lo and hi rad."""
    t = np.asarray(t)
    th = np.abs(np.asarray(theta))
    m = (th > lo) & (th < hi)
    if m.sum() < 5:
        raise ValueError("not enough samples in the fit window")
    lam, _ = np.polyfit(t[m], np.log(th[m]), 1)
    return float(lam)
