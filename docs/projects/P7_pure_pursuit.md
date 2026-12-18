# P7 · Pure pursuit, the standard way

**Book code:** `br2_navigation` (Nav2 for TIAGo: `tiago_nav_params.yaml` uses the DWB local
planner as `FollowPath`). Nav2 is a set of servers; its `controller_server` loads a controller
plugin and exposes the `FollowPath` action.

**You will:** write the regulated pure pursuit law, linearise it to see what the lookahead does,
predict when an actuator lag makes it unstable, add a safety layer, and serve it behind the same
`FollowPath` action Nav2 uses. The same law is also packaged as a real Nav2 controller plugin.

## 1. The law (`dashgo_ctrl_lib/pure_pursuit.hpp`)

The **lookahead point** (x_L, y_L) is where a circle of radius L around the robot leaves the
path (segment–circle intersection, searched from the robot's current progress along the path).
The arc through the robot, tangent to its heading, that passes through it has curvature

  κ = 2 y_L / (x_L² + y_L²)

Command: v = v_desired, reduced on tight arcs (radius < `regulate_radius`) and near the goal;
ω = v κ; if ω saturates, scale v by the same factor so the curvature is kept (Session 2).
If the lookahead point is behind (|angle| > 1.2 rad), rotate in place.

## 2. Linearised on a straight path

Lateral error e, heading error θ (small): ė = v θ, θ̇ = v κ, and the lookahead point is at
y_L ≈ −e − L θ, so κ ≈ −2(e + Lθ)/L². Then

  ë + (2v/L) ė + (2v²/L²) e = 0  →  ω_n = √2 v/L,  ζ = 1/√2

Damping does not depend on L; L sets the speed of convergence: L = 0.2 m gives ω_n = 2.1 rad/s,
L = 1.0 m gives 0.42 rad/s. A long L converges slowly and cuts corners; a short L reacts fast.

**With an actuator lag** τ on the turn rate the characteristic polynomial becomes

  τ s³ + s² + (2v/L) s + 2v²/L² = 0

and Routh's criterion gives stability only if **L > v τ**. With v = 0.3 m/s and τ = 0.3 s:
L > 0.09 m. At L = 0.1 m the oscillatory poles have ζ = 0.026.

## 3. Safety layer (P5 inside P7)

  v ← v · clamp((d_front − d_stop)/(d_slow − d_stop), 0, 1)
  ω ← ω + k_avoid · F_rep,y · (v / v_desired)

The last factor matters: a robot turning in place cannot collide, and without it the repulsion
can cancel the rotation exactly (a deadlock found while building this project).

## 4. The standard

* **Action** `nav2_msgs/action/FollowPath` on `follow_path`: goal = `nav_msgs/Path`, feedback =
  distance to goal and speed, result with Nav2's error codes (`FAILED_TO_MAKE_PROGRESS`,
  `TF_ERROR`, ...). Anything that drives Nav2 can drive `path_follower`.
* **Progress along the path**: search the closest vertex only a little ahead of the previous one
  (Nav2 prunes the plan). Without it a closed path (a square) "reaches its goal" at the start.
  The remaining distance is measured **along** the path.
* **Progress checker** (like Nav2's `SimpleProgressChecker`): abort if the robot does not move
  0.1 m in 10 s.
* **Nav2 plugin**: `dashgo_nav::PurePursuitController` implements `nav2_core::Controller`
  (`configure`, `setPlan`, `computeVelocityCommands`, `setSpeedLimit`) and is exported with
  pluginlib for `controller_server`:
  ```yaml
  controller_server:
    ros__parameters:
      controller_plugins: ["FollowPath"]
      FollowPath:
        plugin: "dashgo_nav::PurePursuitController"
        lookahead: 0.6
  ```

## 5. Tasks

1. Write `lookahead_point` and the command in `pure_pursuit.hpp` (6 tests), then the safety
   layer in `path_follower.cpp`.
2. Lookahead study on the rounded square (start on the path):
   ```bash
   for L in 0.2 0.6 1.0; do
     ros2 launch dashgo_projects nav.launch.py project:=pursuit world:=empty safety:=false x0:=0.5 lookahead:=$L record:=true duration:=50
   done
   ros2 launch dashgo_projects nav.launch.py project:=pursuit world:=empty safety:=false x0:=0.5 lookahead:=0.1 motor_tau:=0.3 record:=true
   ```
3. Posts near the path, with and without the safety layer (`world:=posts safety:=false|true`).
4. Send a goal with the action: `ros2 action send_goal /follow_path nav2_msgs/action/FollowPath "{path: ...}" --feedback`
5. Load the plugin in a Nav2 `controller_server` (optional, needs a full Nav2 bringup).

## 6. Expected response

| Run (rounded square, 2 m) | Cross-track RMS / max |
|---|---|
| L = 0.2 m | 0.003 m / 0.008 m |
| L = 0.6 m | 0.035 m / 0.079 m (cuts the corners) |
| L = 1.0 m | 0.057 m / 0.209 m |
| L = 0.1 m, lag 0.3 s | 0.004 m, ω changes sign 18 times (barely damped; L = 0.6 m: 0) |
| figure-eight, L = 0.6 m | 0.030 m / 0.088 m |

| Posts 0.3 m from the path | Collisions | Closest |
|---|---|---|
| no safety layer | 3–4 | 0.16 m |
| safety layer | 0 | 0.34–0.35 m (it leaves the path to pass: cross-track RMS 0.17 m) |

## 7. Questions

1. Derive κ = 2y_L/L² from the geometry of the arc.
2. Linearise and derive ω_n and ζ. Why is ζ independent of L?
3. Apply Routh to τ s³ + s² + (2v/L)s + 2v²/L² and show L > vτ.
4. Why does a closed path need progress tracking? What would Nav2 do?
5. What is the difference between `path_follower` and `PurePursuitController`, and which
   one would you deploy on a robot that already runs Nav2?

## Toward the visual servo (P8)

The capstone searches the field by following waypoints with this path follower through its `FollowPath` action. When the ball is seen the tree halts the search and the action goal is cancelled. The progress checker and `SkipWaypoint` keep the search going if a leg is blocked. Pure pursuit steers to a point on a path; the visual servo steers to a point it measures: compare the two laws.
