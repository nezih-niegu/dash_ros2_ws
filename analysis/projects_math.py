"""The mathematics of the eight projects, computed (no ROS needed).

    python3 analysis/projects_math.py

Every number the project guides quote as "theory" comes from here; compare it with what
your runs measure.
"""
import math

import numpy as np

np.set_printoptions(precision=4, suppress=True)


def section(t):
    print("\n" + t + "\n" + "-" * len(t))


# --------------------------------------------------------------------------- P1
section("P1  The book's PID, in the z-domain")
T = 0.1                       # book control period [s]
KP, KI, KD = 0.4, 0.05, 0.55  # gains set in HeadController::on_configure
fx, W = 554.26, 640.0
pix_gain = fx / (W / 2)       # normalised error per radian of bearing error (small angles)
map_gain = 0.3                # (max_out - min_out): the PID input is first scaled by 0.3
alpha = T / 0.2               # a 200 ms trajectory replaced every 100 ms: half of it is executed
g = alpha * map_gain * pix_gain
print(f"normalised error per radian: fx/(W/2) = {pix_gain:.3f}")
print(f"loop gain per step (plant+mapping):  g = {alpha} * {map_gain} * {pix_gain:.3f} = {g:.3f}")
print("book 'integral'  I(z) = (2/3) / (1 - (2/3) z^-1): pole 0.667, DC gain "
      f"{(2 / 3) / (1 - 2 / 3):.1f} -> no integral action")
# C(z) as polynomials in z^-1, loop: theta[k+1] = theta[k] + g C(z) z^-d (target - theta)
# characteristic equation with one sample of camera delay (d = 1)
d = 1
num_C = np.polyadd(np.polyadd(np.array([KP]) * np.array([1, -2 / 3]), np.array([KI * 2 / 3, 0])),
                   KD * np.polymul([1, -1], [1, -2 / 3]))       # in z (multiplied by z(z-2/3))
den_C = np.polymul([1, 0], [1, -2 / 3])
# 1 + g C(z) z^-d / (z - 1) = 0  ->  (z-1) z^d den_C + g num_C z  = 0  (num_C, den_C share z^2)
char = np.polyadd(np.polymul(np.polymul([1, -1], [1] + [0] * d), den_C), g * np.polymul(num_C, [1, 0]))
poles = np.roots(char)
print("closed-loop poles:", poles, "max |z| =", f"{max(abs(poles)):.3f}")
C1 = KP + KI * 2.0 + 0.0
Kv = g * C1 / T
w_t = 0.25   # rad/s: the sweeping ball at 2 m, 0.5 m/s
print(f"C(1) = {C1:.2f}  ->  velocity constant Kv = g C(1)/T = {Kv:.2f} 1/s")
print(f"ramp error for a {w_t} rad/s target: {w_t / Kv:.3f} rad = {math.degrees(w_t / Kv):.1f} deg "
      "(measured book run: RMS 9.1 deg, max 12.0 deg)")

section("P1  A proper PID on y' = u with a latency tau")
tau = 0.11
for kp in (2.0, 4.0, 8.0):
    pm = 90.0 - math.degrees(kp * tau)
    print(f"kp = {kp:4.1f}: crossover {kp:.1f} rad/s, phase margin {pm:5.1f} deg, "
          f"ramp error (P) {math.degrees(w_t / kp):.1f} deg")
print(f"stability limit kp < pi/(2 tau) = {math.pi / (2 * tau):.1f} 1/s")
# PI: L = (kp s + ki) e^{-s tau} / s^2
for kp, ki in ((4.0, 2.0), (4.0, 8.0)):
    w = np.logspace(-2, 2, 20000)
    L = (kp * 1j * w + ki) * np.exp(-1j * w * tau) / (1j * w) ** 2
    i = np.argmin(abs(abs(L) - 1))
    print(f"PI kp={kp} ki={ki}: crossover {w[i]:.2f} rad/s, phase margin "
          f"{180 + math.degrees(np.angle(L[i])):.1f} deg, ramp error 0 (type 2)")

# --------------------------------------------------------------------------- P3
section("P3  Kalman filter: steady state of the constant-velocity filter")
dt = 1 / 30
for q, rpx in ((0.5, 1.5), (0.5, 2.5), (8.0, 2.5)):
    r = (rpx / fx) ** 2
    F = np.array([[1, dt], [0, 1]])
    Q = q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
    H = np.array([[1.0, 0.0]])
    P = np.eye(2)
    for _ in range(2000):
        P = F @ P @ F.T + Q
        S = H @ P @ H.T + r
        K = P @ H.T / S
        P = (np.eye(2) - K @ H) @ P
    print(f"q={q:4.1f} R=({rpx} px)^2: gains alpha={K[0, 0]:.3f} beta={K[1, 0] * dt:.4f}, "
          f"sigma_angle={math.degrees(math.sqrt(P[0, 0])):.3f} deg, sigma_rate={math.sqrt(P[1, 1]):.3f} rad/s")
print("measured NIS (2 dof, mean should be 2): R=1.5px -> 3.3, 91 rejected; R=2.0px -> 1.8, 4 rejected; "
      "R=2.5px -> 1.1, 1 rejected")

# --------------------------------------------------------------------------- P4
section("P4  Latency and jitter as delay")
kp = 4.0
for extra, label in ((0.0, "no load"), (0.0247 - 0.02 + 0.0120, "single executor + 28 ms vision")):
    t_eff = tau + extra
    print(f"{label:34s}: effective delay {t_eff * 1e3:5.1f} ms, phase margin "
          f"{90 - math.degrees(kp * t_eff):.1f} deg")
w_b = 0.8
print(f"base turning at {w_b} rad/s, data {tau * 1e3:.0f} ms old: bearing error w*tau = "
      f"{math.degrees(w_b * tau):.1f} deg if the pose at capture is not used")

# --------------------------------------------------------------------------- P5
section("P5  Potential field: lateral stiffness in a corridor")
k_rep, d0, rr = 0.05, 1.0, 0.25
half_w = 0.6
inc = 2 * math.pi / 360


def f_y(y):
    f = 0.0
    for wall in (half_w, -half_w):
        for k in range(360):
            a = -math.pi + inc * k
            s = math.sin(a)
            if abs(s) < 1e-6 or (wall - y) / s <= 0:
                continue
            r = (wall - y) / s
            if r > 8:
                continue
            dd = max(r - rr, 0.05)
            if dd < d0:
                f -= s * k_rep * (1 / dd - 1 / d0) / dd ** 2 * (inc / math.pi)
    return f


ky = -(f_y(0.01) - f_y(-0.01)) / 0.02
print(f"F_y(y) ~ -k_y y with k_y = {ky:.3f} per metre of offset: a smooth restoring force")
print("book law: only the nearest point, |F| = 1 - d: the force jumps when the nearest beam "
      "switches wall -> weaving (measured: y std 0.113 m vs 0.003 m)")

# --------------------------------------------------------------------------- P6
section("P6  Open-loop turning through a motor lag")
w0, t_turn = 0.3, 2.0
for tm in (0.0, 0.4):
    ang = w0 * (t_turn - tm * (1 - math.exp(-t_turn / tm))) if tm > 0 else w0 * t_turn
    print(f"motor tau {tm}: turned {math.degrees(ang):.1f} deg (book wants 34.4)  "
          f"[measured {34.5 if tm == 0 else 27.7}]")
print("hysteresis: a single threshold with noise sigma toggles ~ every cycle the signal is "
      "within ~sigma of it; a band of +-5 sigma almost never does")

# --------------------------------------------------------------------------- P7
section("P7  Pure pursuit linearised on a straight path")
v = 0.3
for L in (0.2, 0.6, 1.0):
    wn = math.sqrt(2) * v / L
    print(f"L = {L}: e'' + (2v/L) e' + (2v^2/L^2) e = 0 -> wn = {wn:.2f} rad/s, zeta = 0.707, "
          f"settling ~ {4 / (0.707 * wn):.1f} s")
for tm in (0.3,):
    print(f"with an actuator lag tau = {tm} s: tau s^3 + s^2 + (2v/L) s + 2v^2/L^2;"
          f" Routh -> stable only if L > v tau = {v * tm:.2f} m")
    for L in (0.1, 0.2):
        p = np.roots([tm, 1, 2 * v / L, 2 * v ** 2 / L ** 2])
        print(f"   L = {L}: poles {p}, least damping zeta = "
              f"{min(-pp.real / abs(pp) for pp in p if abs(pp.imag) > 1e-9):.3f}")

# --------------------------------------------------------------------------- P8
section("P8  Capstone: visual servo to a ball on the floor")
h_cam, r_ball = 0.224 + 0.04 + 0.10, 0.08       # camera height (deck + pan + tilt), ball radius
h = h_cam - r_ball                               # camera above the ball's centre
sig = 2.0 / fx                                   # 2 px of pixel noise, in radians
print(f"camera {h_cam:.3f} m above the floor, {h:.3f} m above the ball's centre; "
      f"pixel noise 2 px = {sig * 1e3:.2f} mrad; half field of view {math.degrees(math.atan(320 / fx)):.1f} deg")
print("ground-plane localisation (ray meets z = r):   radial sigma = (rho^2+h^2)/h * sigma,"
      "  lateral sigma = sqrt(rho^2+h^2) * sigma")
print("apparent size (Z = 2 f r / s), 5 % size noise:  radial sigma = 0.05 * rho")
for rho in (0.6, 1.0, 2.0, 3.0, 5.0):
    rad = (rho ** 2 + h ** 2) / h * sig
    lat = math.hypot(rho, h) * sig
    siz = 0.05 * rho
    fused = 1 / math.sqrt(1 / rad ** 2 + 1 / siz ** 2)
    print(f"  rho {rho:3.1f} m: ground radial {rad * 100:5.1f} cm, lateral {lat * 100:4.1f} cm | "
          f"size radial {siz * 100:5.1f} cm | fused radial {fused * 100:4.1f} cm | "
          f"tilt to centre it {math.degrees(math.atan2(h, rho)):4.1f} deg")
print("-> close up the ground ray wins, far away the size wins: fusing helps only if both "
      "variances are honest (a biased channel with a small sigma drags the estimate)")

print("\nfeatures rho (distance), beta (bearing): rho' = -v cos b,  b' = -w + v sin b / rho")
print("law: e = rho - d*, v = k_rho e cos b, w = k_b b + v sin b / rho")
print("V = e^2/2 + b^2/2  ->  V' = -k_rho e^2 cos^2 b - k_b b^2 <= 0 (zero only at e = b = 0)")
k_r, k_b, d_star, vmax, wmax = 0.6, 1.5, 0.6, 0.3, 1.0
rho_, b_, dt_, t_ = 3.0, math.radians(60), 0.01, 0.0
V0 = 0.5 * (rho_ - d_star) ** 2 + 0.5 * b_ ** 2
worst = -1e9
while t_ < 30 and (abs(rho_ - d_star) > 0.05 or abs(b_) > 0.06):
    e = rho_ - d_star
    v_ = k_r * e * math.cos(b_)
    w_ = k_b * b_ + v_ * math.sin(b_) / rho_
    sc = min(1.0, vmax / max(abs(v_), 1e-9), wmax / max(abs(w_), 1e-9))
    v_, w_ = v_ * sc, w_ * sc
    Vd = e * (-v_ * math.cos(b_)) + b_ * (-w_ + v_ * math.sin(b_) / rho_)
    worst = max(worst, Vd)
    rho_ += -v_ * math.cos(b_) * dt_
    b_ += (-w_ + v_ * math.sin(b_) / rho_) * dt_
    t_ += dt_
print(f"simulated from rho 3.0 m, beta 60 deg (v_max {vmax}, w_max {wmax}, scaled together): "
      f"V {V0:.2f} -> tolerance in {t_:.1f} s, max V' = {worst:.2e} (never positive)")
print("IBVS keeps rho and beta in the camera: lose the ball and the features are gone; "
      "PBVS keeps them in odom: the estimate survives an occlusion but inherits its bias")

section("P8x  Extension: battery as an integrator")
k_move, k_idle = 3.0, 0.4
drain = k_move * 0.3 + k_idle
print(f"dL/dt = -(k_move |v| + k_idle) = -{drain:.2f} %/s at 0.3 m/s: 100 -> 25 % in "
      f"{75 / drain:.0f} s of driving, {75 / k_idle:.0f} s idle")
