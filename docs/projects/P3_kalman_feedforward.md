# P3 · Estimate the target, then feed it forward

**Book code:** `ObjectDetector.cpp` (HSV threshold + image moments) and the lambda in
`object_tracker_main.cpp` that turns the centroid straight into a command. Every detection is
used once, raw, and the controller only reacts to where the ball **was**.

**You will:** fuse the detections with a Kalman filter that also estimates how fast the ball
moves, check that the filter is consistent, and use the estimated rate as feed-forward.

## 1. The measurement

Each `vision_msgs/Detection2D` gives the centroid (u, v) and is stamped with the capture time.
With the camera pose **at that stamp** (tf2, see P4) the pixel becomes a bearing in `head_base`:

  d = R_base←optical · ((u − c_x)/f_x, (v − c_y)/f_y, 1)
  pan = atan2(d_y, d_x),  tilt = atan2(−d_z, √(d_x² + d_y²))

This is an absolute angle of the ball, independent of where the head points.

## 2. Model and filter (`dashgo_ctrl_lib/kalman.hpp`)

State per axis x = [angle, rate], constant velocity with white acceleration of density q:

  F = [[1, Δt], [0, 1]],  Q = q · [[Δt³/3, Δt²/2], [Δt²/2, Δt]],  H = [1, 0],  R = σ²

with σ = σ_px / f_x. Δt is the difference between **capture stamps**, never the arrival times.

  predict: x = F x, P = F P Fᵀ + Q
  update:  ν = z − H x, S = H P Hᵀ + R, K = P Hᵀ S⁻¹,
           x = x + K ν, P = (I − K H) P (I − K H)ᵀ + K R Kᵀ   (Joseph form: stays symmetric)

**Consistency.** NIS = νᵀ S⁻¹ ν is χ² with m degrees of freedom (m = 2: pan and tilt) if the
model is right: its mean must be 2. Too large means the filter believes it is more precise than
it is. Detections with NIS > 11.8 (99.7 %) are rejected as outliers.

**Steady state.** At 30 Hz with q = 0.5 rad²/s³ and σ = 2.5 px, the filter is an α-β filter with
α = 0.75, β = 0.48 and σ_rate = 0.13 rad/s (`analysis/projects_math.py`).

## 3. Feed-forward

With an estimate of the target rate ω̂, the head command becomes

  u = PID(r, θ) + ω̂

The PID only corrects what the model misses; in theory the ramp error goes to zero without an
integral, and without the integral's overshoot at every reversal.

## 4. The standard

* No standard message carries "bearing + rate + covariance", so `dashgo_interfaces` defines
  `TargetEstimate.msg` with a header, the state and a row-major 4×4 covariance (like
  `geometry_msgs/PoseWithCovariance`). Define a message only when nothing standard fits.
* Stamp the output with the **capture time** of the last update; consumers predict to their own
  time (`r = pan + pan_rate · age`).
* Never predict backwards: drop detections whose stamp is not newer than the last one.

## 5. Tasks

1. Write `predict`, `update` and `cv_Q` in `kalman.hpp` (4 tests in `test_kalman`), then the
   TODO in `target_estimator.cpp`.
2. Run with the estimate as reference, first without, then with feed-forward:
   ```bash
   ros2 launch dashgo_projects head.launch.py reference:=estimate kp:=4.0 ki:=0.0 record:=true
   ros2 launch dashgo_projects head.launch.py reference:=estimate feedforward:=true kp:=4.0 ki:=0.0 record:=true
   ```
3. Tune: the score card prints the NIS mean. Run with `r_pixels:=1.5` (the detector's true noise),
   `r_pixels:=2.0` (the default) and `r_pixels:=2.5`. Which one is consistent, and why is the effective noise larger than
   the detector's? (Hint: the camera pose used at capture and the one tf2 interpolates at the stamp
   differ by a few milliseconds × the head speed.)
4. Plot `pan_rate` from `/target_estimate` against the true rate (from `/target/truth`).

## 6. Expected response

| Run | Tracking error | NIS mean (2 = consistent) |
|---|---|---|
| raw detections, P | RMS 7.0°, max 9.0° | – |
| estimate, P | RMS 5.1°, max 6.5° | 1.4 |
| estimate + feed-forward, R = (1.5 px)² | RMS 3.0°, max 7.8° | 3.3, 91 detections rejected |
| estimate + feed-forward, R = (2.0 px)² (default) | RMS 3.0°, max 4.2° | 1.8, 4 rejected |
| estimate + feed-forward, R = (2.5 px)² | RMS 2.2°, max 3.1° | 1.1, 1 rejected |

## 7. Questions

1. Derive Q for white acceleration noise of density q (integrate F(t) G q Gᵀ F(t)ᵀ).
2. Why must Δt come from the stamps and not from the arrival times?
3. What does a NIS mean of 2.9 tell you? Which way do you move R or q?
4. Why does the feed-forward work better than the integral of Project 1 on a triangle wave?
5. Relate the Kalman gain K to the LQR gain of Session 5 (duality).

## Toward the visual servo (P8)

The capstone uses your estimator for three things: the bearing β of the ball (predicted to *now* with its rate), the NIS gate that ignores a bad detection, and the same filter idea in `object_localizer`, now a static 2-D Kalman filter that keeps the ball's position in `odom` with a covariance. The apparent size of the ball, carried in the detection, becomes a distance measurement.
