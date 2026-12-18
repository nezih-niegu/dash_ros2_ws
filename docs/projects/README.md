# Control projects: from the book's examples to a visual-servoing robot

These eight projects follow the five practical sessions. Each starts from a package of
*A Concise Introduction to Robot Programming with ROS 2* (F. Martín Rico, the `book_ros2`
repository), finds the control law hidden in it, does the mathematics, and moves it into
ROS 2 the way the industry does it. The robot is the same Dashgo B1, now with a pan-tilt camera
head (`head:=true`) and a 2D lidar (`lidar:=true`).

**Where it goes.** Projects P1–P7 build, one block at a time, the pieces of a visual-servoing
pipeline; in P8 they are put together: the Dashgo searches a field with its camera, finds a
ball on the floor (possibly behind a wall), keeps its head on it and drives up to it.

```
P1 head PID ─┐
P2 ros2_control head ─┤
P3 Kalman bearing ────┼─▶ head on the ball ─┐
P4 stamps / tf2 ──────┘                     ├─▶ ball in odom ─▶ P8 visual servo (IBVS / PBVS)
P5 safety layer ──────────────────────────────────────────────▶      ▲
P6 guards ─▶ ObjectSeen ─┐                                           │
P7 FollowPath ─▶ search ─┴─▶ behaviour tree: search ⇄ approach ──────┘
```

Every guide ends with a section *Toward the visual servo* that says what its block does in the
capstone.

| # | Book package | Control mathematics | ROS 2 standard | Time |
|---|---|---|---|---|
| [P1](P1_pid_done_right.md) | `br2_tracking` | z-domain analysis of the book's PID, loop type, ramp error, discrete PID with filtered derivative and anti-windup | lifecycle node, validated parameters, gtest | 2 sessions |
| [P2](P2_ros2_control_plugin.md) | `br2_tracking` | the same loop at a fixed 100 Hz, speed integrated on position interfaces | `controller_interface` plugin, `generate_parameter_library`, real-time rules | 2 sessions |
| [P3](P3_kalman_feedforward.md) | detector + tracker | constant-velocity Kalman filter, noise tuning, NIS, feed-forward | custom message with covariance, `vision_msgs` | 2 sessions |
| [P4](P4_time_in_the_loop.md) | `br2_tf2_detector`, `br2_deep_ros` | latency as e^(-s tau), phase margin, jitter, disturbance feed-forward | tf2 lookups at the stamp and "time travel", executors, callback groups | 1-2 sessions |
| [P5](P5_potential_fields.md) | `br2_vff_avoidance` | potential fields (Khatib), gradient, local minima, corridor stiffness | `LaserScan` semantics, REP-103, markers, latched goals | 1-2 sessions |
| [P6](P6_hybrid_automata.md) | `br2_fsm_bumpgo_*`, `br2_bt_bumpgo` | hybrid automata: guards, hysteresis, open- vs closed-loop modes | state topic, parameters, behaviour trees | 1 session |
| [P7](P7_pure_pursuit.md) | `br2_navigation` | pure pursuit, linearised lateral dynamics, lookahead as a gain, stability with lag | `nav2_msgs/FollowPath` action, Nav2 controller plugin, progress checker | 2 sessions |
| [P8](P8_visual_servo_capstone.md) | `br2_bt_patrolling`, `br2_tracking`, `br2_tf2_detector` | visual servoing (IBVS / PBVS), Lyapunov with saturation, ground-plane localisation and its covariance | custom action and message, BehaviorTree.CPP v4, the whole stack | 2–3 sessions |
| [P8x](P8x_battery_patrol.md) | `br2_bt_patrolling` | supervisory control, battery as an integrator (extension) | BehaviorTree.CPP v4 | 1 session |

## How every project works

1. **Read the book's code** named at the top of the guide, run it in its original form
   (`law:=book`, `variant:=book`) and measure it.
2. **Do the maths** in the guide and run `python3 analysis/projects_math.py`: it prints every
   theoretical number the guides quote, so you can compare your hand calculations.
3. **Write the TODOs.** The control laws live in `dashgo_ctrl_lib` (no ROS inside), so they are
   unit-tested in milliseconds:
   ```bash
   colcon build --packages-select dashgo_ctrl_lib && colcon test --packages-select dashgo_ctrl_lib
   colcon test-result --verbose
   ```
   The tests fail until your code is right. Then the nodes (`dashgo_head`, `dashgo_nav`,
   `dashgo_head_controller`) have their own TODOs.
4. **Measure the expected response** with the launch files and `record:=true`: every run prints
   a score card and writes a CSV you can plot.
5. **Hand in** the answers to the questions, your plots and your score cards.

## Workspace additions

```
src/dashgo_ctrl_lib/          header-only laws + gtests  (P1 pid, P3 kalman, P5 vff, P6 hybrid, P7 pure_pursuit, P8 visual_servo)
src/dashgo_interfaces/        TargetEstimate.msg, LoopTiming.msg, ObjectEstimate.msg, ApproachObject.action
src/dashgo_head/              head_tracker (lifecycle), target_estimator, object_localizer (P1, P3, P4, P8)
src/dashgo_head_controller/   HeadTrackingController ros2_control plugin           (P2)
src/dashgo_nav/               vff_node, bumpgo_fsm, path_follower, patrol_bt, Nav2 plugin (P5-P8x)
                              visual_servo (action server), servo_bt / find_and_reach.xml   (P8)
src/dashgo_projects/          head.launch.py, nav.launch.py, servo.launch.py, worlds (field.yaml), recorders, configs
src/dashgo_sim/               + target_camera_sim, lidar_sim
analysis/projects_math.py     the theory of every project
tools/verify_projects.sh      runs every expected response headless
```

Build everything once with `./scripts/build.sh` (or `colcon build`). The C++ packages need a
compiler and, from ROS 2 Jazzy: `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`,
`ros-jazzy-generate-parameter-library`, `ros-jazzy-behaviortree-cpp`, `ros-jazzy-nav2-core`,
`ros-jazzy-nav2-msgs`, `ros-jazzy-nav2-util`, `ros-jazzy-nav2-costmap-2d`, `ros-jazzy-vision-msgs`
(the install script of Session 1 already installs them).
