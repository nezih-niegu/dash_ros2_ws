# P6 · Bump-and-go as a hybrid automaton

**Book code:** `br2_fsm_bumpgo_cpp/BumpGoNode.cpp` (and its Python twin): FORWARD, BACK, TURN,
STOP; one beam straight ahead (`ranges[size/2] < 1.0`); back 2 s; turn 2 s at 0.3 rad/s.
`br2_bt_bumpgo` is the same behaviour as a behaviour tree.

**You will:** write the FSM as a hybrid automaton (continuous dynamics in each mode, guards on
the transitions), see why a single beam, a single threshold and a timed turn are fragile, and
fix each with a control idea.

## 1. The automaton

A hybrid automaton has **modes** q ∈ {FORWARD, BACK, TURN, STOP}, a **flow** in each mode
(the unicycle with v, ω constant or given by a controller), **guards** that enable transitions
and **resets** (what is set when a mode is entered: the timer, the turn target).

| From → To | Book guard | Hybrid guard |
|---|---|---|
| FORWARD → BACK | one beam at 0° < 1.0 m | closest point in the swept corridor (x > 0, \|y\| < 0.30 m) below `near_on` (hysteresis) |
| BACK → TURN | t > 2 s | t > 1 s; reset: target = yaw + 1.2 rad towards the freer side |
| TURN → FORWARD | t > 2 s | yaw within 0.05 rad of the target for 0.2 s (dwell) |
| any → STOP | no scan for 1 s | same |

## 2. Three fragile choices, three fixes

**One beam.** A thin post 10 cm left of the axis is invisible to `ranges[size/2]`. Look at the
region the body will actually sweep: laser points moved to `base_link` with x > 0 and
|y| < r_robot + margin (0.21 + 0.09 m). An angular sector is not enough: a ±20° sector misses a
post that passes close to the robot's side (we measured grazing contacts with it).

**One threshold.** A guard `d < 1.0` with noise σ on d toggles at every sample while d ≈ 1.0
(chattering). Hysteresis: become "near" below `on`, "clear" only above `off`. With a band of
±5σ the guard almost never chatters (test: ≤ 1 toggle in 1000 samples vs > 100 with one
threshold).

**Timed turn.** The book turns ω₀ = 0.3 rad/s for 2 s and hopes for 0.6 rad. Through a motor lag
τ the real angle is

  θ = ω₀ (T − τ (1 − e^(−T/τ)))

0.60 rad (34.4°) with τ = 0, but 0.48 rad (27.5°) with τ = 0.4 s. A closed-loop turn
(ω = k · wrap(θ_target − θ), done after a dwell inside the tolerance) reaches the angle
whatever the motors do.

## 3. The standard

* The state is published on `~/state` (`std_msgs/String`, `transient_local`): anyone can see the
  mode, the recorder counts transitions.
* Every constant of the book is a parameter (`near_on`, `near_off`, `back_time`, `turn_angle`,
  `corridor_half_width`, `variant`).
* Commands are `geometry_msgs/TwistStamped` (Jazzy's `diff_drive_controller` expects it).
* Optional: write the same behaviour as a behaviour tree, like `br2_bt_bumpgo`, reusing
  `Hysteresis` and `TurnController` in BT nodes (P8 shows the BT machinery).

## 4. Tasks

1. Write `Hysteresis::update` and `TurnController::update` in `dashgo_ctrl_lib/hybrid.hpp`
   (3 tests), then the automaton in `dashgo_nav/src/bumpgo_fsm.cpp`.
2. Two minutes in the cluttered room, book vs hybrid, with and without motor lag:
   ```bash
   ros2 launch dashgo_projects nav.launch.py project:=bumpgo variant:=book   world:=clutter record:=true duration:=120
   ros2 launch dashgo_projects nav.launch.py project:=bumpgo variant:=hybrid world:=clutter record:=true duration:=120
   ros2 launch dashgo_projects nav.launch.py project:=bumpgo variant:=book   world:=clutter motor_tau:=0.4 record:=true duration:=120
   ```
3. From the CSV, measure the yaw change of every TURN and compare with the formula above.
4. Draw the automaton of your variant with its guards and resets.

## 5. Expected response

| Run (120 s, clutter) | Collisions | Closest | Turn angle (mean) |
|---|---|---|---|
| book (4 runs) | 5–9 per run | 0.12 m | 34.4–34.9° |
| hybrid, swept corridor (2 runs) | 0 | 0.31–0.42 m | 66.7–66.8° (target 68.8°, tolerance 2.9°) |
| book, motor lag 0.4 s | 5 | 0.12 m | 27.9° (theory 27.5°) |
| hybrid, motor lag 0.4 s (2 runs) | 0 | 0.29–0.45 m | 69.7–69.8° |
| hybrid with a ±20° sector instead of the corridor | 2 (grazing, closest 0.20 m) | – | – |

## 6. Questions

1. Write the flow of the unicycle in each mode.
2. Derive the open-loop turn angle through a first-order lag.
3. How wide must the hysteresis band be compared with the noise? What does it cost?
4. Why is the dwell time needed in the turn's guard?
5. Which part of this automaton would you move to a behaviour tree, and which would you keep as a
   controller?

## Toward the visual servo (P8)

The capstone's tree switches from searching to approaching with the guard `ObjectSeen`, written the way this project teaches: the estimate must be fresh and the ball must have been seen continuously for 0.6 s (hysteresis in time), so one lucky frame does not stop the search. The corridor guard you used for the bump-and-go is the same function the servo's safety layer uses.
