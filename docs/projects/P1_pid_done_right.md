# P1 · A PID done right

**Book code:** `br2_tracking/src/br2_tracking/PIDController.cpp`, `HeadController.cpp`,
`object_tracker_main.cpp`. The robot looks at a coloured ball and turns its head to keep it in
the centre of the image.

**You will:** write the book's controller as a discrete transfer function, predict its
tracking error, then replace it with a PID that measures `dt`, filters its derivative and does
not wind up, and prove both in simulation.

## 1. What the book's PID really is

```cpp
output = direction * min_output_ + ref * (max_output_ - min_output_);  // input scaled by 0.3
int_error_ = (int_error_ + output) * 2.0 / 3.0;                          // "integral"
double deriv_error = output - prev_error_;                               // "derivative"
output = KP_ * output + KI_ * int_error_ + KD_ * deriv_error;
```

Write it with the shift operator z⁻¹ (one call = one sample, T = 0.1 s):

* "integral": I(z) = (2/3) / (1 − (2/3) z⁻¹). A **low-pass filter** with a pole at 0.667 and
  DC gain I(1) = 2. It does not integrate: a constant error gives a constant output.
* "derivative": D(z) = 1 − z⁻¹. A difference **without dt**: change the loop rate and the
  derivative gain changes with it.
* C(z) = K_P + K_I · I(z) + K_D · D(z), with K_P = 0.4, K_I = 0.05, K_D = 0.55 → C(1) = 0.5.

**The plant.** The detector gives the ball's pixel `u`. The book normalises it,
`e = 2u/W − 1`, which is not an angle: with a 60° field of view the image edge is 0.52 rad and
the book calls it 1. For small angles e ≈ (f_x / (W/2)) · Δ = 1.732 Δ, where Δ is the bearing
error. The command `position = feedback − output`, sent as a 200 ms trajectory every 100 ms,
moves the head by about half of `output` per step. So, per sample,

  θ[k+1] = θ[k] + g · C(z) · Δ[k − d],  with g = 0.5 · 0.3 · 1.732 = 0.26 and d = 1 (camera delay).

**Loop type.** The head is an integrator (θ[k+1] = θ[k] + …): the loop is **type 1** even
without integral action. A still ball is centred exactly; a ball moving at ω rad/s is followed
with a constant lag

  e_ss = ω / K_v,  K_v = g · C(1) / T = 0.26 · 0.5 / 0.1 = 1.30 s⁻¹.

For the sweeping ball (ω ≈ 0.25 rad/s) that is **0.19 rad = 11.0°**. A real integral would make
the loop type 2 and remove this lag.

Check: `python3 analysis/projects_math.py` prints these numbers and the closed-loop poles
(largest |z| = 0.857: stable, slow).

## 2. The PID you write (`dashgo_ctrl_lib/pid.hpp`)

Continuous law, derivative on the measurement y (not on the error, so a jump of the reference
does not kick the output) and filtered with time constant t_f:

  u = k_p e + k_i ∫ e dt + k_d · s/(t_f s + 1) · (−y)

Discretise with the **measured** dt of every call:

| Term | Discrete form |
|---|---|
| P | k_p e |
| I (forward Euler) | I ← I + k_i e dt |
| D (backward Euler on k_d s/(t_f s + 1)) | D ← (t_f D − k_d (y − y_prev)) / (t_f + dt) |
| limits | u = clamp(P + I + D, u_min, u_max) |
| anti-windup (conditional integration) | do not accept the new I if u is saturated and e pushes further into the limit |

Rules: `dt ≤ 0`, NaN or inf → return the last output; the first call has no derivative.

**With latency.** The real head loop is y′ = u with a delay τ ≈ 0.11 s (camera + transport).
For a P controller L(s) = k_p e^(−sτ)/s: crossover at ω_c = k_p, phase margin
PM = 90° − k_p τ (in degrees: 90 − 57.3 k_p τ). k_p = 4 gives PM = 64.8°; the loop becomes
unstable at k_p = π/(2τ) = 14.3 s⁻¹. A PI (k_p = 4, k_i = 2) keeps PM = 57.5° and removes the
ramp error.

## 3. The ROS 2 standard

The book's `HeadController` is a lifecycle node. Keep that, and add what it misses:

* **Validated parameters**: every gain is declared with a `FloatingPointRange` and a
  description; `law` and `rate_hz` are read-only. Try `ros2 param set /head_tracker kp -1`.
* **Live tuning**: gains are re-read every cycle, the integral is kept (bumpless).
* **Joint states by name**: `/joint_states` has several publishers (the head's broadcaster and
  the wheels). The first version of this node read the wheel message as if it were the head
  and sent the head back to 0 every few cycles. Always match `name[i]`.
* **Hold, do not recentre** when the target is lost (the book recentres after 100 ms).
* **Streaming trajectories**: a one-period trajectory that ends moving is rejected by Jazzy's
  `joint_trajectory_controller` ("Velocity of last trajectory point ... is not zero") unless
  `allow_nonzero_velocity_at_trajectory_end: true` (see `head_controllers.yaml`).

## 4. Tasks

1. Run the book's law and record it:
   ```bash
   ros2 launch dashgo_projects head.launch.py law:=book rate_hz:=10.0 record:=true duration:=30
   ```
2. Do section 1 by hand: I(z), D(z), C(1), K_v, e_ss. Compare with the score card.
3. Write `Pid::update()` in `dashgo_ctrl_lib/include/dashgo_ctrl_lib/pid.hpp` until
   `colcon test --packages-select dashgo_ctrl_lib` passes `test_pid` (7 tests).
4. Run P, then PI, on the sweep and on the step target (`mode:=step`):
   ```bash
   ros2 launch dashgo_projects head.launch.py law:=pid kp:=4.0 ki:=0.0 record:=true
   ros2 launch dashgo_projects head.launch.py law:=pid kp:=4.0 ki:=2.0 record:=true
   ```
5. Find the gain at which the loop oscillates (`ros2 param set /head_tracker kp ...` while it
   runs) and compare with π/(2τ).

## 5. Expected response

| Run | Tracking error (sweep, 26 s) |
|---|---|
| book, 10 Hz | RMS 9.1°, max 12.0° (theory: lag 11.0°) |
| P, k_p = 4, 50 Hz | RMS 7.0°, max 9.0° |
| PI, k_p = 4, k_i = 2 | RMS 6.8°, max 10.1° (no ramp lag, larger overshoot at each reversal) |

`test_pid`: 7/7. (`mode:=step` jumps the ball 53°, beyond the ±30° field of view: the head
loses it. Explain why a pure step test is impossible with this camera.)

The PI is not better on a triangle wave: it wins on the long ramps but pays at
every reversal, where its integral has to unwind. That is why Project 3 adds a feed-forward.

## 6. Questions

1. Show that the book's "integral" has DC gain 2. What steady output does a constant error of
   0.3 give with K_I = 1? (The test `BookPid.ItsIntegralIsALowPassFilterWithGainTwo` checks it.)
2. Why is the head loop type 1 even without an integrator in the controller?
3. The book runs at 10 Hz. If you run its PID at 50 Hz, what happens to its derivative term,
   and why does `Pid` not have this problem?
4. Derive PM = 90° − k_p τ for L(s) = k_p e^(−sτ)/s. What k_p gives 45°?
5. Explain, with a sketch of u(t), why conditional integration reduces the overshoot after
   saturation (test `AntiWindupLimitsOvershoot`: 1.3 % vs 66 % without it).

## Toward the visual servo (P8)

The head PID you write here is the one that keeps the camera on the ball in the capstone, while the base drives and turns. Anti-windup matters there: when the ball is lost the head scans, and an integrator wound up during the search would throw the head off the ball the moment it comes back. Its loop gain also sets how fast the bearing β settles, and β is one of the two features the servo drives to zero.
