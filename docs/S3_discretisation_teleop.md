# Session 3 · Discretisation criteria for teleoperated control

**Goal:** every ROS controller is a *discrete-time* system. You will see, measure and explain how the sampling period and the discretisation method change what the robot does, using keyboard teleoperation.

| You will learn | You will deliver |
|---|---|
| ZOH, forward/backward Euler, Tustin, exact discretisation | Table: final position error vs integrator and `dt` |
| Stability of a discretised first-order filter | Plots of `/cmd_vel_raw` vs `/cmd_vel` for 3 methods |
| Sampling-period rules of thumb | A justified choice of `Ts` for the Dashgo |
| Slew-rate (acceleration) limiting | |

---

## 1. The pipeline

```
teleop_twist_keyboard ─/cmd_vel_raw─▶ cmd_shaper (Ts, method) ─/cmd_vel─▶ kinematic_sim (dt, integrator, motor τ)
```

```bash
# terminal 1
ros2 launch dashgo_bringup s3_teleop.launch.py method:=zoh sample_time:=0.02 integrator:=euler motor_tau:=0.15
# terminal 2 (needs the keyboard focus)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw
# terminal 3
ros2 run rqt_plot rqt_plot /cmd_vel_raw/linear/x /cmd_vel/linear/x /dashgo/applied_twist/twist/linear/x
```

A key press is a **step** (0 → 0.5 m/s instantly), and it holds until the next key. That is a zero-order hold (ZOH) made by a human. Real wheels cannot follow a step; the shaper turns it into a feasible reference.

## 2. Discretising the plant (the simulator)

The simulator integrates the unicycle with `integrator := euler | midpoint | rk4 | exact`. `exact` assumes the input is constant during `dt` (ZOH), so the robot moves on a circular arc:

$$x_{k+1}=x_k+\tfrac{v}{\omega}\left[\sin(\theta_k+\omega\,dt)-\sin\theta_k\right],\quad y_{k+1}=y_k-\tfrac{v}{\omega}\left[\cos(\theta_k+\omega\,dt)-\cos\theta_k\right]$$

Forward Euler moves along the *old* heading for the whole step. The heading itself is integrated exactly, so with constant inputs Euler traces a closed **polygon** instead of the circle. The position error is bounded but proportional to `dt` (first order). Midpoint is second order; RK4 and `exact` are practically exact.

**Experiment A.** Hold a fast teleop turn (`v = 0.5`, `ω = 1.5`) for two turns at `dt` ∈ {0.02, 0.1, 0.25, 0.5} with each integrator. Record the largest distance from the exact path (log the `exact` run as reference).

## 3. Discretising the controller (the shaper)

A first-order filter $\tau\dot y + y = u$ becomes $y_{k+1}=a\,y_k+(1-a)\,u_k$ with:

| Method | $a$ | Stable when |
|---|---|---|
| Forward Euler | $1 - T_s/\tau$ | $T_s < 2\tau$ (oscillates if $T_s>\tau$) |
| Backward Euler | $1/(1+T_s/\tau)$ | always (but sluggish) |
| Tustin (bilinear) | $(2\tau - T_s)/(2\tau + T_s)$ | always (frequency warping) |
| ZOH (exact) | $e^{-T_s/\tau}$ | always, exact for step inputs |

**Experiment B.** `tau:=0.1`, then `sample_time` ∈ {0.02, 0.15, 0.25} for `euler`, `tustin`, `zoh`.

**Experiment C.** `method:=slew` with `max_lin_acc:=0.8`: a rate limiter instead of a filter. Compare the overshoot of the robot.

## 4. Choosing the sampling period

* Rule of thumb: $T_s \le \tau_{fastest}/10$, or a sampling frequency 10–20× the closed-loop bandwidth.
* Do not sample slower than the information arrives (teleop key repeat ≈ 10–30 Hz; odometry 50 Hz), and do not sample much faster than the actuators can follow.
* ROS timers jitter. `use_measured_dt:=true` in the simulator integrates with the real period; compare the result.
* Hold the last command (ZOH) and always add a **command timeout**: if the keyboard dies, the robot must stop.

## Expected response

* Experiment A, maximum deviation from the exact path:

  | dt [s] | rad per step | Euler | Midpoint | RK4 |
  |---|---|---|---|---|
  | 0.02 | 0.03 | 1.0 cm | < 0.1 mm | ≈ 0 |
  | 0.10 | 0.15 | 5.0 cm | 0.6 mm | ≈ 0 |
  | 0.25 | 0.38 | 12.5 cm | 3.9 mm | ≈ 0 |
  | 0.50 | 0.75 | 25.1 cm | 1.6 cm | 0.1 mm |

  Euler's error ≈ `v·dt`: halve the step and the error halves. For the unicycle the plant integrator is a small effect at the usual `dt = 0.01–0.02 s`. The controller discretisation below is not.
* Experiment B, `euler` at `Ts = 0.25 s = 2.5τ`: $a = 1 - 2.5 = -1.5$, so **unstable**. Measured live on `/cmd_vel` with a constant 0.5 m/s key:
  `-2.03, 4.3, -5.2, 9.04, -12.3, 19.7, -28.3, 43.7, -64.4, 97.8, …` (grows ×1.5 every sample, alternating sign).
  `zoh` with the same `Ts`: `0, 0.459, 0.497, 0.5`, smooth and exact.
* At `Ts = 0.15 s = 1.5τ`, Euler gives $a=-0.5$: stable, but each step overshoots and changes sign (ringing).
* `slew` produces straight ramps (0.8 m/s²) and no overshoot.

## Tasks
1. Fill in the table of Experiment A and explain geometrically why Euler draws a polygon whose error is proportional to `dt`.
2. Derive $a$ for Tustin from $s \approx \frac{2}{T_s}\frac{z-1}{z+1}$.
3. Find the largest `Ts` for which Euler does not ring for `tau = 0.3`. Check it in ROS.
4. Choose `Ts` and the method for the Dashgo shaper and justify both in 5 lines.
