# P8 · Capstone: find the ball with the camera and drive to it

**Book code:** `br2_bt_patrolling` (the tree, `GetWaypoint`, `Move`, `TrackObjects`),
`br2_tracking` (the head), `br2_tf2_detector` (a detection turned into a frame).

**You will:** put the seven projects together into one visual-servoing pipeline. The Dashgo
drives around a field, looks for a ball lying on the floor with its pan-tilt camera, keeps its
head on the ball once it sees it, works out where the ball is, and drives up to it until it
stops 0.6 m in front of it, facing it. The ball may be hidden behind a wall, so the robot has
to search first.

```
 camera ──Detection2D──▶ target_estimator ──TargetEstimate──▶ head_tracker ──▶ head_controller (JTC)
  (P3: stamp, size)        (P3: Kalman, NIS)                  (P1 PID, P4 stamps, scan when lost)
        │                                                              │ joint_states
        └──────────────────▶ object_localizer ◀────── tf2 at the stamp ┘
                             (P4 time travel; ray ∩ floor, size; static Kalman in odom)
                                        │ ObjectEstimate
 find_and_reach (BT, P6/P8x) ── ObjectSeen? ── no ──▶ FollowPath waypoints (P7) + LookAround
                                        │ yes
                                        └──▶ approach_object action ──▶ visual_servo ──▶ cmd_vel
                                             (IBVS or PBVS law, Lyapunov; P5 safety layer)
```

| Block | Comes from | What it gives the pipeline |
|---|---|---|
| head PID, anti-windup, filtered D | P1 | the camera stays on the ball while the base moves |
| ros2_control head, JTC | P2 | position commands at a fixed rate, `joint_states` with the head angles |
| Kalman bearing + rate, NIS | P3 | a smooth bearing β and its rate; rejects bad detections |
| stamps, tf2 time travel, base feed-forward | P4 | the head angle **when the picture was taken**; the head does not lag when the base turns |
| repulsive field, corridor | P5 | the servo slows and steers round obstacles on the way to the ball |
| guards with hysteresis | P6 | `ObjectSeen` needs 0.6 s of sightings, not one lucky frame |
| FollowPath, progress checker | P7 | the search route, and skipping a blocked waypoint |
| behaviour tree, halting | P8x | search ⇄ approach, retry after the ball is lost |

## 1. The features and the plant

Use two features of the ball in the robot's frame (`base_link`): its horizontal distance ρ and
its bearing β (positive to the left). For a unicycle (v, ω) and a ball that does not move:

  ρ' = −v cos β        β' = −ω + v sin β / ρ

The task is to drive e = ρ − d* (d* = 0.6 m, the stand-off) and β to zero.

## 2. The law and its Lyapunov function

  v = k_ρ e cos β        ω = k_β β + v sin β / ρ

The second term of ω cancels the way driving forward turns the bearing. Take
V = ½e² + ½β². Then

  V' = e ρ' + β β' = −k_ρ e² cos² β − k_β β² ≤ 0

and V' = 0 only at e = β = 0, so the stand-off pose is asymptotically stable (|β| < 90°).
**Saturation:** if v > v_max or ω > ω_max, divide **both** by the same factor s ≥ 1. The
direction of (v, ω) is unchanged and V' is scaled by 1/s, so it stays negative. Clipping each
one separately breaks the proof (try it in the unit test).

`analysis/projects_math.py` simulates the law from ρ = 3 m, β = 60° with v_max = 0.3 m/s and
ω_max = 1 rad/s: it reaches the tolerance in 10.7 s and V' is never positive.

## 3. Where are ρ and β? Two answers

**IBVS (image-based).** Keep the features in the picture.
β = head pan + the Kalman bearing in the image, predicted to *now* with its rate (P3, P4).
ρ from the apparent size: a ball of radius r seen s pixels wide is at Z = 2 f r / s along the
ray, so ρ = √(D² − h²) + the camera's x offset, with D = Z √(1 + x_n² + y_n²). No map, no
odometry, no tf2 to `odom`, but if the ball leaves the picture the features are gone.

**PBVS (position-based).** Put the ball in `odom` first, then compute ρ and β from the robot's
pose. `object_localizer` builds the measurement:

* **Ground plane.** The ball lies on the floor, so its centre is at z = r. Take the ray through
  the pixel, expressed in `odom` with the camera pose **at the stamp** (P4), and intersect it
  with z = r. The error comes from the pixel noise σ (2 px = 3.6 mrad):
  radial (ρ² + h²)/h · σ, lateral √(ρ² + h²) · σ, with h = 0.284 m the camera above the
  ball's centre.
* **Size.** The same Z = 2 f r / s, 5 % size noise: radial 0.05 ρ.
* **Fused.** Both, each with its own covariance, in a static Kalman filter in `odom` with a NIS
  gate.

| ρ | ground radial | ground lateral | size radial | fused radial | tilt to see it |
|---|---|---|---|---|---|
| 0.6 m | 0.6 cm | 0.2 cm | 3.0 cm | 0.6 cm | 25° |
| 2.0 m | 5.2 cm | 0.7 cm | 10 cm | 4.6 cm | 8° |
| 5.0 m | 32 cm | 1.8 cm | 25 cm | 20 cm | 3° |

The ground ray is excellent close by and poor far away (a pixel of tilt is metres of floor);
the apparent size degrades only linearly. The filter keeps the estimate during an occlusion,
which IBVS cannot do, but it inherits any bias of the localisation.

**The NIS gate can lock a filter out.** If the first measurements are poor (far away, through
a doorway) the filter becomes confident in a wrong place and the gate then rejects every good
measurement. `object_localizer` counts rejections in a row; after 10 it re-initialises from
the measurement. Without this the fused run finished 0.66 m away and 7.7° off.

## 4. Search, then approach: the tree

```xml
<RetryUntilSuccessful num_attempts="5">
  <Sequence>
    <ReactiveFallback>
      <ObjectSeen min_time="0.6" max_age="0.5"/>
      <KeepRunningUntilFailure>
        <Sequence> GetWaypoint → Fallback(FollowPath, SkipWaypoint) → LookAround(5 s) </Sequence>
      </KeepRunningUntilFailure>
    </ReactiveFallback>
    <ApproachObject standoff="0.6" mode="{mode}"/>
  </Sequence>
</RetryUntilSuccessful>
```

* `ReactiveFallback` ticks `ObjectSeen` before the search on every tick. The moment it succeeds
  the search branch is **halted**: the `FollowPath` goal is cancelled (P8x).
* `ObjectSeen` is a guard with hysteresis in time (P6): the estimate must be fresh (< 0.5 s) and
  the ball seen continuously for 0.6 s.
* `ApproachObject` is an action client of `approach_object`
  (`dashgo_interfaces/action/ApproachObject`). Its feedback carries ρ, β and V, so you can watch
  the Lyapunov function fall. It fails when the ball has not been seen for 1.5 s (IBVS) or
  10 s (PBVS), and `RetryUntilSuccessful` searches again.
* While nothing is seen the head **scans** (pan triangle ±1.2 rad, tilt 0.15 rad down);
  `LookAround` turns the base at each waypoint.

## 5. The standard

* A custom action with goal, feedback and result; the server accepts one goal at a time and
  aborts cleanly on loss, the client cancels on halt.
* A custom message with a covariance (`ObjectEstimate`), like `geometry_msgs` does.
* tf2 lookups at the measurement stamp (`odom ← camera_optical_frame`), never `Time(0)`
  for a moving camera.
* The control law lives in `dashgo_ctrl_lib/visual_servo.hpp`, with no ROS inside, and is
  unit-tested (V' < 0, saturation keeps the direction, it reaches the stand-off, the ray hits
  the floor, the ground depth is worse than the bearing far away).
* The servo shares the safety layer of P5/P7: speed scaled by the free corridor ahead and a
  repulsive steering term.

## 6. Tasks

1. Write `servo_law()` and `ray_plane()` in `dashgo_ctrl_lib/visual_servo.hpp` until
   `colcon test --packages-select dashgo_ctrl_lib` passes the six `visual_servo` tests.
2. Write the measurement in `object_localizer.cpp`: the ground-plane point with
   `ground_covariance()`, and the size point with a radial covariance (0.05 ρ)².
3. Write the IBVS distance in `visual_servo.cpp` (size → Z → D → ρ, then the low-pass filter).
4. Write `ObjectSeen::tick()` in `servo_bt.cpp`.
5. Run the four cases and keep the score cards:
   ```bash
   ros2 launch dashgo_projects servo.launch.py object:="[3.5, -1.2]" mode:=ibvs record:=true
   ros2 launch dashgo_projects servo.launch.py object:="[3.5, -1.2]" mode:=pbvs record:=true
   ros2 launch dashgo_projects servo.launch.py object:="[5.0, 3.0]"  mode:=ibvs record:=true
   ros2 launch dashgo_projects servo.launch.py object:="[5.0, 3.0]"  mode:=pbvs record:=true
   ```
   (the second ball is behind the inner wall; add `localizer:=ground|size|fused`,
   `stamp_mode:=latest base_feedforward:=false` for the ablations).
6. Plot the robot's path, the ball and ρ, β, V against time from the CSV, and mark when
   `ObjectSeen` first succeeded.
7. Move a waypoint so that a search leg crosses the inner wall. What does the safety layer do,
   what does the progress checker do, and what does the tree do?

## 7. Expected response

Measured with `tools/verify_projects.sh` (`ONLY=servo` runs just these), stand-off 0.6 m,
tolerance 5 cm and 0.06 rad. Distance and bearing are the **true** ones, from the simulator.

| Run | First seen | Finished | Approaches | Final distance / bearing | Collisions (closest) |
|---|---|---|---|---|---|
| visible ball (3.5, −1.2), IBVS | 2.2 s | 16.2 s | 1 | 0.627 m / 0.0° | 0 (1.32 m) |
| visible ball, PBVS fused | 2.8 s | 17.1 s | 1 | 0.624 m / 0.0° | 0 (1.32 m) |
| hidden ball (5.0, 3.0), IBVS | 14.3 s | 80.0 s | 4 (2–4 over runs) | 0.611 m / 0.1° | 0 (0.72 m) |
| hidden ball, PBVS fused | 8.9 s | 34.8 s | 1 | 0.621 m / 0.0° | 0 (0.36 m) |
| hidden, PBVS ground plane only | 6.1 s | 33.2 s | 1 | 0.624 m / 0.0° | 0 (0.36 m) |
| hidden, PBVS apparent size only | 13.7 s | 85.3 s | 2 | 0.628 m / 0.1° | 0 (0.22 m) |
| hidden, PBVS, no stamps, no base feed-forward | 14.2 s | 90.2 s | 2 | 0.627 m / 0.1° | **1** (0.15 m) |
| hidden, IBVS, no stamps, no base feed-forward | 13.9 s | 75.5 s | 4 | 0.592 m / −0.4° | 0 (0.90 m) |

When the ball is first seen depends on where the search happens to look, so it varies between
runs by several seconds. Every run ends inside the tolerance: the law converges; what the
blocks change is how often the ball is lost on the way, and how close the robot gets to walls.

What to see in the runs:

* **Visible ball:** seen within 1–2 s, no search; the head locks, the base turns, ρ and V fall
  smoothly.
* **Hidden ball, IBVS:** the robot sees the ball through the gap past the end of the inner
  wall, starts the approach, then the wall's end hides it again: the approach aborts after
  1.5 s, the tree searches, sees it again, and so on, two to four times. With PBVS the
  estimate in `odom` survives the occlusion and one approach is enough, in less than half the
  time.
* **Size only:** with 5 % size noise the estimate is poor far away; the first approach lost
  the ball (no update for 10 s) and the robot passed 0.22 m from a wall.
* **No time travel (`stamp_mode:=latest`, no base feed-forward):** the localiser places the
  ball with the camera pose of the wrong instant whenever the base turns, and the head lags
  (P4). Two approaches, 90 s, and one touch of the wall.

## 8. Questions

1. Derive ρ' and β' for a unicycle and a fixed point. Where does the v sin β / ρ term come
   from, and what happens to it as ρ → 0?
2. Show V' ≤ 0 for the law. Then clip v and ω separately and find a state where V' > 0.
3. Derive the ground-plane covariance from the geometry of the ray. Why is the lateral error
   so much smaller than the radial one?
4. At which distance are the ground and the size measurements equally precise? Check with
   `projects_math.py`.
5. Give one advantage of IBVS and one of PBVS that showed up in your runs.
6. Why does the NIS gate need a way out (re-initialisation)? What would a robot do without it?
7. Why must the localiser use the camera pose at the stamp, and not the latest one, while the
   base is turning at 1 rad/s and the picture is 100 ms old? How far off would the ball be at
   ρ = 3 m?
8. Draw the full graph: nodes, topics, the two actions, the tf2 frames and the rate of each loop.

## Extension

[P8x · the battery patrol](P8x_battery_patrol.md): the book's patrolling tree with a battery
model. Put `BatteryOK` in front of the search branch of `find_and_reach.xml` so that the robot
goes to recharge in the middle of a search.
