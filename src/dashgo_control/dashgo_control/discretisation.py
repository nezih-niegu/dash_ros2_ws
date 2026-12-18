"""Discretisations of tau*y' + y = u and a slew-rate limiter (copy of dashgo_sim.models)."""
import math

# ---------------------------------------------------------------------------
# First-order actuator (wheel motor + low-level loop) and its discretisations
# ---------------------------------------------------------------------------
DISCRETISATIONS = ("euler", "backward", "tustin", "zoh")


def first_order_coeffs(tau, dt, method="zoh"):
    """Return (a, b) so that y[k+1] = a*y[k] + b*u[k] approximates tau*y' + y = u.

    euler    : a = 1 - dt/tau                (unstable if dt > 2 tau)
    backward : a = 1/(1 + dt/tau)            (always stable, sluggish)
    tustin   : a = (2tau - dt)/(2tau + dt)   (bilinear, b uses u[k] only here)
    zoh      : a = exp(-dt/tau)              (exact for step-wise constant u)
    """
    if tau <= 0.0:
        return 0.0, 1.0  # ideal actuator: y follows u instantly
    if method == "euler":
        a = 1.0 - dt / tau
    elif method == "backward":
        a = 1.0 / (1.0 + dt / tau)
    elif method == "tustin":
        a = (2.0 * tau - dt) / (2.0 * tau + dt)
    elif method == "zoh":
        a = math.exp(-dt / tau)
    else:
        raise ValueError(f"unknown discretisation '{method}', use one of {DISCRETISATIONS}")
    return a, 1.0 - a


class FirstOrderLag:
    """Discrete first-order lag, y[k+1] = a*y[k] + b*u[k]."""

    def __init__(self, tau, dt, method="zoh", y0=0.0):
        self.a, self.b = first_order_coeffs(tau, dt, method)
        self.y = y0

    def step(self, u):
        self.y = self.a * self.y + self.b * u
        return self.y


class RateLimiter:
    """Slew-rate limiter: |y[k+1]-y[k]| <= max_rate*dt (acceleration limit)."""

    def __init__(self, max_rate, y0=0.0):
        self.max_rate = max_rate
        self.y = y0

    def step(self, u, dt):
        d = max(-self.max_rate * dt, min(self.max_rate * dt, u - self.y))
        self.y += d
        return self.y


