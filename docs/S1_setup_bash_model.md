# Session 1 · Setup, bash scripting and the simulation model

**Goal:** a working ROS 2 Jazzy machine, a reproducible environment written as bash scripts, and a correct model of the Dashgo B1 shown in RViz2.

| You will learn | You will deliver |
|---|---|
| Ubuntu 24.04 + ROS 2 Jazzy install (apt) | `03_check_env.sh` output with 0 failures |
| Bash: `set -euo pipefail`, functions, arrays, `getopts`, idempotent scripts | Screenshot of RViz2 with the Dashgo and its TF tree |
| ROS 2 graph: nodes, topics, DDS, domains, QoS | Answers to the 5 questions at the end |
| URDF/xacro, TF, `robot_state_publisher` | |

---

## 1. Install Ubuntu 24.04 (pick one)

| Option | When | Notes |
|---|---|---|
| **Native / dual boot** (recommended) | Your own laptop | Best GPU support for RViz2 and Gazebo. Disable Secure Boot only if the NVIDIA driver needs it. |
| **Virtual machine** (VirtualBox / VMware / UTM on Apple silicon) | Shared or work PC | Give it ≥ 8 GB RAM, 4 cores, 40 GB disk and enable 3D acceleration. Gazebo will be slow: use the Session 5 fallback simulator. |
| **WSL2 on Windows 11** | No dual boot allowed | `wsl --install -d Ubuntu-24.04`. GUI apps work through WSLg. Multicast discovery between Windows and WSL is limited: keep all nodes inside WSL. |

> ROS 2 Jazzy (LTS, supported to May 2029) targets Ubuntu 24.04. The newer LTS, Lyrical (Ubuntu 26.04), also works with this code, but every command here says `jazzy`.

## 2. Install ROS 2 with a script, not by hand

```bash
cd ~/dashgo_ros2_ws/scripts
chmod +x *.sh
./01_install_ros2_jazzy.sh        # 20-40 min, safe to run twice
./02_setup_bashrc.sh 17           # 17 = YOUR domain id (ask the instructor for yours)
source ~/.bashrc
./03_check_env.sh                 # must end with "All checks passed."
```

Read `01_install_ros2_jazzy.sh` before you run it; you will be asked about it. Bash ideas to recognise:

| Line | Why it is there |
|---|---|
| `set -euo pipefail` | stop at the first error, an unset variable or a failed pipe |
| `info() { … }` | functions keep scripts readable |
| `PACKAGES=( … )` and `"${PACKAGES[@]}"` | arrays, quoted so names with spaces survive |
| `[[ … ]] \|\| fail "…"` | guard clauses: check, then fail early with a clear message |
| `if ! dpkg -s … ; then` | idempotency: do not repeat work that is already done |
| `sed -i "/BEGIN/,/END/d"` in `02_…` | replace a managed block instead of appending duplicates |
| `exit "$fails"` in `03_…` | the exit code reports success, so CI can use it |

**Exercise 1:** add a `-y` flag (use `getopts`) to `02_setup_bashrc.sh` that skips the backup. Test it with `bash -n` and `shellcheck`.

## 3. Build the workspace

```bash
cd ~/dashgo_ros2_ws
./scripts/build.sh -t              # rosdep + colcon build --symlink-install + unit tests
source install/setup.bash
```

Expected: `Summary: 4 packages finished`, and the tests report `19 passed`.

## 4. The ROS 2 graph and DDS: what is really happening

* A **node** is a process (or part of one) that talks over **topics** (publish/subscribe), **services** (request/response) and **actions** (long goals with feedback).
* ROS 2 does not have a master: nodes **discover each other** through the **DDS** middleware (Data Distribution Service, an OMG industry standard used in defence, aviation and automotive). The default implementation in Jazzy is eProsima Fast DDS (`rmw_fastrtps_cpp`); Cyclone DDS (`rmw_cyclonedds_cpp`) is the main alternative.
* **`ROS_DOMAIN_ID`** isolates groups of machines on the same network. Everybody in the lab uses a different one.
* **QoS** (Quality of Service) is a contract between publisher and subscriber:

| Policy | Values | Rule of thumb |
|---|---|---|
| Reliability | `RELIABLE` / `BEST_EFFORT` | commands and states you must not lose: reliable. High-rate sensors: best effort. |
| History + depth | `KEEP_LAST n` / `KEEP_ALL` | controllers want only the newest sample: depth 1 |
| Durability | `VOLATILE` / `TRANSIENT_LOCAL` | `/robot_description` is transient local, so late joiners still receive it |

Compatibility: a BEST_EFFORT subscriber can read a RELIABLE publisher; the reverse **does not connect**, and you only get a warning.

**Try it (two terminals):**
```bash
ros2 run demo_nodes_cpp talker
ros2 topic echo /chatter --qos-reliability best_effort     # works
ros2 topic pub /test std_msgs/msg/String "{data: hi}" --qos-reliability best_effort
ros2 topic echo /test --qos-reliability reliable           # incompatible: nothing arrives
```
Then switch the DDS vendor and repeat: `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`. (Both terminals must use the same vendor.)

## 5. Practice: "this is the Dashgo… oops"

Open the model you are given:
```bash
ros2 launch dashgo_description display.launch.py model:=dashgo_b1_broken.urdf
```
It loads, and it looks bad: half the body is under the floor, the wheels lie flat, and the
wheel sliders spin them like turntables. The meshes are fine. The **transformations** are wrong.
Copy the file to your own package and fix it, one transformation at a time:

| Fix | Element | Broken | Correct | How you prove it |
|---|---|---|---|---|
| 1 | `chassis_joint` `<origin>` | `xyz="0 0 0"` | `z = 0.11125` (mesh lowest point is −0.111 m) | body sits on the grid |
| 2 | wheel joint `<origin>` z | `0` | `0.062` (= wheel radius) | wheels touch the floor |
| 3 | wheel `<visual><origin>` rpy | `1.5708 0 0` | `0 0 0` (left) / `0 0 3.1416` (right) | tyres stand upright |
| 4 | wheel joint `<axis>` | `0 0 1` | `0 1 0` (the axle) | slider rolls the wheel |
| 5 | where `base_link` is | 0.110 m behind the axle | under the axle midpoint; chassis moves back to x = −0.110026 | Session 2: wheels roll without slipping |

Tools for each step:
```bash
check_urdf <(xacro my_dashgo.urdf)                 # tree and syntax
ros2 run tf2_ros tf2_echo base_link wl_link        # expect  0.000  0.165  0.062
ros2 run tf2_tools view_frames                     # the TF tree as a PDF
```
**Joint types you will meet:** `fixed` (chassis, casters), `continuous` (the wheels: no limits),
`revolute` (limited angle; the passenger's joints in Session 5), `prismatic` (linear slide).
`robot_state_publisher` turns the URDF plus `/joint_states` into `/tf` and `/tf_static`;
`joint_state_publisher_gui` gives you the sliders.

When all five fixes pass, compare with the reference model `dashgo_b1.urdf.xacro`.

## 6. Simulation considerations: the model

Launch the reference model:
```bash
ros2 launch dashgo_description display.launch.py
```

What the original ROS 1 package did, and what we changed for ROS 2:

| Topic | Original (ROS 1) | ROS 2 version | Why it matters |
|---|---|---|---|
| Build system | catkin, `rospy` | ament (`ament_python`, `ament_cmake`), `rclpy` | colcon builds both |
| Launch | XML `.launch` | Python `.launch.py` | logic, arguments, conditions |
| Reference frame | `base_link` 0.11 m behind the axle | `base_link` **under the axle midpoint** | the kinematic model rotates about this point; otherwise the wheels slide sideways in RViz |
| Physics data | visuals only | inertia, collisions, casters, effort limits | needed by Gazebo and any dynamics |
| Wheel joint publisher | bug: left velocity written in index 0 | fixed | read code critically |
| Angles | `tf_conversions` | small helper (`yaw_to_quaternion`) | that package does not exist in ROS 2 |

Frames you must see in RViz2 (TF display, "Show Names"):
`base_link → chassis`, `base_link → wl_link / wr_link`, `base_link → caster_front / caster_rear`.

Key numbers (keep them, every session uses them): wheel radius **r = 0.062 m**, wheel separation **L = 0.330 m**.

Other simulation considerations you will meet this week:
1. **Time.** A simulator may run faster or slower than the wall clock. Nodes then use `use_sim_time:=true` and read `/clock` (Session 5).
2. **Sampling.** Every simulated step integrates the model over `dt`; the integrator and `dt` change the answer (Session 3).
3. **Timers, not `while` loops.** In ROS 2 the executor calls your timer callback at a fixed period; never block it with `sleep`.
4. **Units and frames.** SI units, right-handed frames, x forward, y left, z up (REP 103/105).

## Expected response

* `03_check_env.sh` → all ✔.
* Your fixed copy of `dashgo_b1_broken.urdf`: `tf2_echo base_link wl_link` gives `0.000 0.165 0.062`, the body is on the floor.
* RViz2 shows the red Dashgo; moving the wheel sliders spins the wheels about their own axle.
* `ros2 run tf2_tools view_frames` produces a PDF with the tree above.
* `ros2 topic info /robot_description -v` shows durability `TRANSIENT_LOCAL`.

## Questions (hand in)
1. What happens to two robots with the same `ROS_DOMAIN_ID` on one Wi-Fi network?
2. Why is `/robot_description` transient local?
3. Which QoS combination silently fails, and how would you detect it?
4. Why must `base_link` sit under the axle midpoint for a differential-drive robot?
5. For each of the five fixes, which URDF element did you change and what did RViz show before and after?
6. Name two things in `01_install_ros2_jazzy.sh` that make it safe to run twice.
