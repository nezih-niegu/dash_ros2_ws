# ROS 2 with the Dashgo B1: five practical sessions

ROS 2 Jazzy · Ubuntu 24.04 · DDS · ros2_control · Gazebo Harmonic

This workspace ports the original ROS 1 (catkin/rospy) Dashgo B1 package to ROS 2 and builds a five-session practical course on it. Each session has a guide in `docs/` and a narrated video of the expected response.

| Session | Topic | Guide | Launch |
|---|---|---|---|
| S1 | Setup, bash scripting, DDS/QoS, the simulation model | `docs/S1_setup_bash_model.md` | `dashgo_description display.launch.py` |
| S2 | Your controller is a node; the same node through ros2_control | `docs/S2_controller_in_a_topic.md` | `s2_sim`, `s2_ros2_control_mock` |
| S3 | Discretisation criteria for teleoperated control | `docs/S3_discretisation_teleop.md` | `s3_teleop` |
| S4 | Lyapunov stability: design and on-line verification | `docs/S4_lyapunov.md` | `s4_lyapunov` |
| S5 | Challenge: balance a nervous 91 kg passenger, then deliver him | `docs/S5_challenge_nervous_passenger.md` | `s5_challenge_gazebo`, `s5_challenge_dynamic` |

### After the sessions: eight control projects

Built on *A Concise Introduction to Robot Programming with ROS 2* (`book_ros2`): each project takes
one of its packages, finds the control law, does the mathematics and moves it into ROS 2 the
standard way. P1–P7 each build one block of a visual-servoing pipeline; P8 puts them together:
the robot searches a field with its camera, finds a ball on the floor and drives up to it.
Overview and guides: [`docs/projects/README.md`](docs/projects/README.md).

| # | Project | Guide | Launch |
|---|---|---|---|
| P1 | A PID done right (z-domain, anti-windup, lifecycle node) | `docs/projects/P1_pid_done_right.md` | `head.launch.py law:=book\|pid` |
| P2 | The loop as a ros2_control controller plugin | `docs/projects/P2_ros2_control_plugin.md` | `head.launch.py controller:=plugin` |
| P3 | Kalman filter of the target + feed-forward | `docs/projects/P3_kalman_feedforward.md` | `head.launch.py reference:=estimate` |
| P4 | Time in the loop: stamps, tf2 time travel, executors | `docs/projects/P4_time_in_the_loop.md` | `head.launch.py executor:=… stamp_mode:=…` |
| P5 | Potential fields (Khatib) and local minima | `docs/projects/P5_potential_fields.md` | `nav.launch.py project:=vff` |
| P6 | Bump-and-go as a hybrid automaton | `docs/projects/P6_hybrid_automata.md` | `nav.launch.py project:=bumpgo` |
| P7 | Pure pursuit: FollowPath action + Nav2 plugin | `docs/projects/P7_pure_pursuit.md` | `nav.launch.py project:=pursuit` |
| P8 | Capstone: find the ball with the camera and servo to it (IBVS / PBVS) | `docs/projects/P8_visual_servo_capstone.md` | `servo.launch.py object:="[5.0, 3.0]" mode:=ibvs\|pbvs` |
| P8x | Extension: behaviour-tree patrol with a battery | `docs/projects/P8x_battery_patrol.md` | `nav.launch.py project:=patrol` |

The control laws of the projects are left as TODOs with failing unit tests
(`colcon test --packages-select dashgo_ctrl_lib`).

## Quick start

```bash
cd ~/dashgo_ros2_ws/scripts && chmod +x *.sh
./01_install_ros2_jazzy.sh && ./02_setup_bashrc.sh <your_domain_id>
source ~/.bashrc && ./03_check_env.sh
cd .. && ./scripts/build.sh -t
ros2 launch dashgo_description display.launch.py
```

## Packages

| Package | Build | Contents |
|---|---|---|
| `dashgo_description` | ament_cmake | xacro model (base_link under the axle), Dashgo meshes, the generated passenger model and its meshes, ros2_control xacro + controller YAML, RViz configs, Gazebo arena |
| `dashgo_sim` | ament_python | `kinematic_sim` (4 integrators, motor lag), `wheel_joint_pub`, `dynamic_sim` (stand-in for Gazebo + diff_drive_controller), `nervous_passenger` |
| `dashgo_control` | ament_python | `go_to_goal`, `cmd_shaper`, `lyapunov_controller`, `passenger_challenge`, `identify_passenger`, `mission` (box-payload practice track); pure-Python `control_laws.py`, `balance.py`, `challenge_logic.py` |
| `dashgo_bringup` | ament_python | launch files for every session, Gazebo bridge config |

`tools/build_passenger.py` regenerates `urdf/passenger.urdf.xacro` from the person model (Guayabera, 14 links / 13 joints): Winter mass fractions scaled to 91 kg, inertias from each segment's convex hull, passive spring-damper joints, a T-pose, the two sway joints and the Gazebo joint-force inputs.

## Verified behaviour (what the videos show)

All numbers in the guides were measured with this code: unit tests, headless ROS 2 runs, and Gazebo Harmonic 8 with gz_ros2_control on Jazzy. Highlights:
* S2: square goals reached at 8.0 / 16.6 / 24.9 / 33.3 s; through ros2_control both controllers are active and the wheel interfaces claimed.
* S3: a forward-Euler filter with Ts = 2.5τ is unstable on `/cmd_vel` (−2.03, 4.3, −5.2, 9.04 …); ZOH reaches 0.5 smoothly.
* S4: pose controller with 0 samples where V increases; a naive law with a weak heading gain diverges.
* S5: with no controller the passenger falls about 2 s after release (Gazebo λ ≈ 1.86 s⁻¹); the reference design passes in Gazebo.

## Assumptions to discuss with students

* Robot mass 20 kg and 2.5 N m per wheel are course assumptions, not datasheet values.
* The Dashgo B1 is advertised for about 50 kg; the 91 kg passenger is a deliberate stress scenario.
* The passenger's ankle stiffness is set below m·g·h on purpose: a "nervous" person who has lost active balance.
