# P5 · Potential fields: the VFF, done as a gradient

**Book code:** `br2_vff_avoidance/src/br2_vff_avoidance/AvoidanceNode.cpp`. An attractive vector
(1, 0) "go forward", a repulsive vector from the **nearest** laser point with magnitude 1 − d,
their sum turned into v = |F| and ω = atan2(F_y, F_x), both clamped.

**You will:** write the field as the gradient of a potential, see what that buys (smooth forces,
no dependence on the laser's resolution, a proper stop), and what it cannot fix (local minima).

## 1. The potential

  U(p) = k_att · |p − g|  +  Σ_i ½ k_rep (1/d_i − 1/d₀)²   (only points with d_i < d₀)

  F = −∇U:  F_att = k_att · (g − p)/|g − p| · min(|g − p|, 1)
            F_rep,i = k_rep (1/d_i − 1/d₀) / d_i² · (p − o_i)/|p − o_i| · Δθ/π

d_i is measured from the robot's skin (range − robot radius). The weight Δθ/π makes the sum an
integral over angle: a 360-beam and a 1440-beam laser give the same force (test
`ForceIndependentOfTheNumberOfBeams`).

**From force to a unicycle.** With a = atan2(F_y, F_x):

  v = clamp(k_v |F| cos a, 0, v_max),  ω = clamp(k_ω a, −ω_max, ω_max)

The cos a matters: when the force points backwards, v = 0. The book's v = |F| drives forward at
full speed into an obstacle straight ahead (test `ForcePointingBackwardsStopsTheRobot`).

## 2. Two classic results

**Corridor.** Near the centre line of a corridor of half-width w, both walls push and the
lateral force is F_y ≈ −k_y y: a spring. With the gradient field k_y = 4.4 per metre and the robot
stays on the centre line. The book's field uses one point; when the nearest point jumps from one
wall to the other, the force jumps: the robot weaves.

**Local minimum.** With a wall between the robot and the goal, F_att + F_rep = 0 at some point on
the axis: the robot stops there for ever (test `WallBetweenRobotAndGoalIsALocalMinimum`).
Potential fields are local; escaping needs a planner (P7, P8) or a different field.

## 3. The standard

* `sensor_msgs/LaserScan`: skip NaN, ±inf and readings outside [range_min, range_max]
  (`scan_to_points`). The book used the raw minimum, inf included.
* Frames (REP-103/105): points from the `laser` frame are moved to `base_link` with tf2; the goal
  (`geometry_msgs/PoseStamped`, any frame) is transformed to `base_link` too.
* A goal published once must be received by a node started later: publisher and subscriber both
  `transient_local`. (A volatile subscriber never gets the stored sample.)
* Stop when the scan is stale (the book returned without publishing: the last command stayed).
* Debug markers: `visualization_msgs/MarkerArray` from the robot to the tip of each force (the
  book swapped the start and end points).

## 4. Tasks

1. Write `vff_repulsive` and `force_to_twist` in `dashgo_ctrl_lib/vff.hpp` (6 tests in `test_vff`).
2. Corridor (start 0.25 m off centre) and U trap, book vs gradient:
   ```bash
   ros2 launch dashgo_projects nav.launch.py project:=vff law:=book   world:=corridor y0:=0.25 goal:="[7.0, 0.0, 1.0]" record:=true
   ros2 launch dashgo_projects nav.launch.py project:=vff law:=khatib world:=corridor y0:=0.25 goal:="[7.0, 0.0, 1.0]" record:=true
   ros2 launch dashgo_projects nav.launch.py project:=vff law:=khatib world:=u_trap goal:="[4.0, 0.0, 1.0]" record:=true
   ```
3. Compute k_y numerically from `vff_repulsive` and compare with the corridor CSV
   (`y` after the first 1.5 m).
4. Find a goal in the arena the field cannot reach, and explain why.

## 5. Expected response

| Run | Result |
|---|---|
| book, corridor | goal reached, lateral y within −0.18 … +0.22 m (σ = 0.113 m) |
| gradient, corridor | goal reached, y within −0.005 … +0.018 m (σ = 0.003 m) |
| book, U trap | ignores the goal, hits the wall (closest 0.12 m, 1 collision) |
| gradient, U trap | stops 0.43 m from the wall: local minimum, goal not reached (2.47 m left) |
| gradient, arena, goal (2.5, 2.2) | reached in 24 s, closest obstacle 0.41 m |

## 6. Questions

1. Derive F_rep from U_rep.
2. Why does weighting each beam by Δθ/π make the force independent of the laser resolution?
3. Linearise the corridor: write ÿ in terms of y with v constant. What kind of system is it?
4. Prove that a local minimum exists on the axis of the U trap.
5. Why must the goal subscription be `transient_local`?

## Toward the visual servo (P8)

The visual servo has a safety layer built from this project: its forward speed is scaled by the free corridor ahead (`corridor_min`) and a repulsive steering term pushes it away from walls and posts on the way to the ball. It is a layer, not the controller: far from obstacles it does nothing, so the Lyapunov argument of the servo still holds.
