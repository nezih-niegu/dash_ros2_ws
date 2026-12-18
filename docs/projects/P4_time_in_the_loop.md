# P4 · Time in the loop: stamps, frames and executors

**Book code:** `br2_tf2_detector` (`ObstacleDetectorImprovedNode` looks up `odom → base_laser_link`
at the scan stamp, minus 0.3 s) and `br2_deep_ros` (executors, callback groups, `strategy_1..3`
measuring how callbacks delay each other).

**You will:** treat every delay as a pure delay e^(−sτ) in the loop, measure where it comes from,
and remove the parts that are avoidable: the wrong camera pose, the executor queue, the motion
of the base.

## 1. Delay costs phase

For the head loop L(s) = C(s) e^(−sτ)/s, a delay τ subtracts ω τ radians of phase at every
frequency. With a P controller (crossover ω_c = k_p):

  PM = 90° − (180/π) k_p τ

| Source | τ |
|---|---|
| camera + detection (simulated) | 100 ms |
| control period / 2 (sample and hold) | 10 ms at 50 Hz |
| executor queue under load (measured) | +5 ms mean period, 12 ms jitter, up to 40 ms |

k_p = 4 with τ = 110 ms: PM = 64.8°; with the executor load: 60.6°.

## 2. Use the camera pose at the stamp (tf2)

A pixel tells where the ball was **relative to the camera when the image was taken**. Combine it
with the camera orientation of that instant:

```cpp
tf_buffer_->lookupTransform(base_frame_, frame_id, stamp, timeout);              // at the stamp
```

The book's detector does the same for the laser (`lookupTransform("odom", "base_laser_link",
stamp − 0.3 s)`). Using the latest transform instead pairs an old pixel with a new pose.

**When the base turns**, `head_base` turns with it: a bearing in `head_base` at the stamp is
not the bearing in `head_base` now. tf2's *time travel* goes through a fixed frame:

```cpp
tf_buffer_->lookupTransform(base_frame_, rclcpp::Time(0),     // target frame, newest time
                            frame_id, stamp,                  // source frame at the capture
                            "odom", timeout);                 // fixed frame
```

The rest of the base's motion is a known **disturbance**: the base turns at ω_b (from odometry),
so the pan joint must turn at −ω_b to keep the camera still. Feed it forward:
u_pan = PID + ff − ω_b.

## 3. Executors and callback groups

The book's `object_tracker_main.cpp` puts the detector (heavy image processing) and the head
controller in one `SingleThreadedExecutor`. The control timer then waits behind every image
callback: its period becomes irregular (jitter) and longer.

| `executor:=` | What it does |
|---|---|
| `single` | everything in one thread (the book) |
| `groups` | `MultiThreadedExecutor` with 2 threads, the controller in its own `MutuallyExclusive` callback group |
| `separate` | one `SingleThreadedExecutor` per node, each in its own thread (book `strategy_2`) |

`head_tracker` publishes `LoopTiming` on `/head_tracker/timing` every 2 s: measured period mean,
standard deviation (jitter), maximum, and the age of the data it used.

## 4. Tasks

1. Executors, with 28 ms of simulated image processing per frame:
   ```bash
   ros2 launch dashgo_projects head.launch.py executor:=single vision_load_ms:=0  record:=true
   ros2 launch dashgo_projects head.launch.py executor:=single vision_load_ms:=28 record:=true
   ros2 launch dashgo_projects head.launch.py executor:=groups vision_load_ms:=28 record:=true
   ros2 topic echo /head_tracker/timing
   ```
2. The base oscillates (peak 0.8 rad/s, period 4 s) and the ball is still:
   ```bash
   ros2 launch dashgo_projects head.launch.py mode:=static base_rotation:=0.8 stamp_mode:=stamp record:=true
   ros2 launch dashgo_projects head.launch.py mode:=static base_rotation:=0.8 stamp_mode:=fixed_frame record:=true
   ros2 launch dashgo_projects head.launch.py mode:=static base_rotation:=0.8 stamp_mode:=fixed_frame base_feedforward:=true record:=true
   ```
3. Write the `fixed_frame` branch in `head_tracker.cpp` (TODO) and explain each argument of the
   six-argument `lookupTransform`.
4. Compute PM for each measured delay and relate it to the score cards.

## 5. Expected response

| Run | Loop period (mean / jitter / max) | Tracking error |
|---|---|---|
| single, no load | 20.0 / 0.4 / 24 ms (one start-up outlier can raise the max) | RMS 6.5° |
| single, 28 ms load | 24.7 / 12.0 / 40 ms | RMS 9.0°, max 11.5° |
| groups, 28 ms load | 20.0 / 0.6 / 25 ms | RMS 6.7° |
| separate, 28 ms load | 20.0 / 0.6 / 26 ms | RMS 6.8° |

| Base oscillating, still ball | Tracking error |
|---|---|
| latest pose (`stamp_mode:=latest`) | RMS 14.3°, max 21.2° |
| pose at the stamp (`head_base`) | RMS 15.3°, max 22.0° |
| time travel through `odom` | RMS 13.7°, max 19.7° |
| time travel + base-rate feed-forward | RMS 7.0°, max 10.4° |

The big gain is the feed-forward: the base's rotation is a disturbance the head loop (crossover
4 rad/s, 110 ms of delay) cannot reject by feedback alone. Run-to-run spread is about ±1.5°.

## 6. Questions

1. Why does a single-threaded executor add delay even when the CPU is not saturated?
2. With `MultiThreadedExecutor`, what does a `MutuallyExclusive` callback group guarantee, and
   what would go wrong with a `Reentrant` group for the controller?
3. Write the time-travel transform as a product of three transforms.
4. With τ = 128 ms, what is the largest k_p before PM drops below 45°?
5. Why is the base-rate feed-forward a *disturbance* feed-forward, and what sensor would you use
   on the real robot?

## Toward the visual servo (P8)

This is the project the capstone depends on most. The localiser intersects the camera ray with the floor using the camera pose **at the stamp** of the picture (time travel through `odom`). With the latest pose instead, a 100 ms old picture taken while the base turns at 1 rad/s is off by 0.1 rad, 30 cm at 3 m. The base feed-forward keeps the head on the ball when the servo turns the robot. Run the capstone with `stamp_mode:=latest base_feedforward:=false` to see what is lost.
