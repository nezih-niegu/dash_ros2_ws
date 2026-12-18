# Session 2 · Controlling a basic robot: your controller is a node

**Goal:** close the loop in ROS 2. A simulator publishes the state, a controller node subscribes to it and publishes a velocity command. Then you drive the same robot through **ros2_control**, the framework industry uses to run controllers against real or simulated hardware.

| You will learn | You will deliver |
|---|---|
| rclpy node anatomy: subscriptions, publishers, timers, parameters | `go_to_goal` reaching the 1.5 m square, rosbag of the run |
| Separating the control law (pure Python) from ROS plumbing | `rqt_graph` screenshot |
| Parameters from YAML, live re-tuning | Error plot (distance and heading) |
| ros2_control: controller_manager, hardware interface, diff_drive_controller | Same controller running through ros2_control (mock) |

---

## 1. The plant: kinematic Dashgo

`dashgo_sim/kinematic_sim.py` is the ROS 2 port of the original simulator. Unicycle model:

$$\dot x = v\cos\theta,\quad \dot y = v\sin\theta,\quad \dot\theta=\omega,\qquad v=r\frac{\omega_R+\omega_L}{2},\ \ \omega=r\frac{\omega_R-\omega_L}{L}$$

It subscribes to `/cmd_vel` (`geometry_msgs/Twist`), integrates every `sample_time` with a **timer**, and publishes `/odom` and the TF `odom → base_link`. If no command arrives for `cmd_timeout` s it stops the robot. That safety rule exists in every real driver.

## 2. Anatomy of a controller node

Open `dashgo_control/node_base.py`. Every controller in this course has the same three parts:

```python
self.create_subscription(Odometry, "odom", self._on_odom, 10)   # 1. read the state (store it)
self.timer = self.create_timer(1.0 / self.rate, self._on_timer) # 2. compute at a FIXED rate
self._cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)     # 3. publish the actuation
```

Rules:
* Do not compute the control in the odometry callback. Odometry may arrive late, twice or not at all, and the controller must run at its own rate.
* Do not send a command before the first state has arrived (`if self.pose is None: return`).
* Keep the maths in `control_laws.py` (no ROS imports) so you can unit-test it with `pytest`.

The law (`control_laws.go_to_goal`):

$$e_d=\sqrt{\Delta x^2+\Delta y^2},\quad e_\theta=\operatorname{wrap}(\operatorname{atan2}(\Delta y,\Delta x)-\theta),\quad v=k_v e_d\cos e_\theta\ (\ge 0),\quad \omega=k_\omega e_\theta$$

`saturate_twist` scales $v$ and $\omega$ **together**, so the path curvature is preserved when the limits bite.

## 3. Run it

```bash
ros2 launch dashgo_bringup s2_sim.launch.py            # sim + go_to_goal (square) + RViz2
ros2 run rqt_graph rqt_graph
ros2 topic echo /dashgo/control_error                  # x = distance, y = heading error
ros2 param set /go_to_goal kv 1.0                       # live re-tuning
./scripts/record_run.sh s2                              # record your evidence
```
RViz2: use the **2D Goal Pose** tool to send a new goal (`/goal_pose`).

Custom waypoints from the command line:
```bash
ros2 run dashgo_control go_to_goal --ros-args -p waypoints:="[2.0, 0.0, 2.0, 2.0]" -p kv:=0.8
```

## 4. The same controller through ros2_control

```bash
ros2 launch dashgo_bringup s2_ros2_control_mock.launch.py
ros2 control list_controllers           # joint_state_broadcaster, diff_drive_controller: active
ros2 control list_hardware_interfaces   # leftWheel/velocity [claimed] ...
```

```
go_to_goal ──TwistStamped──▶ /diff_drive_controller/cmd_vel
                               diff_drive_controller (plugin, runs inside controller_manager at 100 Hz)
                                 • inverse kinematics  (v, ω) → (ω_R, ω_L)
                                 • velocity / acceleration limits, command timeout
                                 • odometry from the wheel encoders → /diff_drive_controller/odom
                               hardware interface (here: mock_components/GenericSystem)
                                 • command interface: <wheel>/velocity
                                 • state interfaces:  <wheel>/position, <wheel>/velocity
```

Things to notice:
* Your node did not change. Only **remappings** (`cmd_vel → /diff_drive_controller/cmd_vel`) and `cmd_vel_stamped: true` did: in Jazzy, diff_drive_controller only accepts `TwistStamped`.
* The hardware is declared in the URDF (`dashgo.ros2_control.xacro`). Swapping `mock_components/GenericSystem` for a real driver plugin or `gz_ros2_control/GazeboSimSystem` changes nothing else (Session 5).
* The limits live in `config/dashgo_controllers.yaml`, not in your code.

## Expected response

* Kinematic sim: the robot turns towards each corner while it slows down, then drives. Goals are reached at t ≈ 8.0, 16.6, 24.9 and 33.3 s, and the log prints `Reached goal 0 … 1 … 2 … 3`.
* `/odom` at 50 Hz (`ros2 topic hz /odom`, std ≈ 0.5 ms).
* `ros2 topic info /odom -v`: the sim and `go_to_goal` are RELIABLE, `wheel_joint_pub` is BEST_EFFORT, and they still connect (Session 1 rule).
* Distance error: a decaying curve, saturated at the start (v_max = 0.5 m/s). Heading error: a fast drop at every corner.
* ros2_control mock: practically the same square, each goal reached ≈ 0.1–0.5 s later, because diff_drive_controller limits the acceleration. The corners bulge out about 25 cm in both runs: the law keeps driving while it turns (the `cos e_θ` factor), which is expected.

## Tasks
1. Tune `kv`, `kw` for the fastest square without overshoot > 3 cm. Plot both errors.
2. Remove `cos(e_θ)` from the law and describe what changes at the corners.
3. Write a pytest for `saturate_twist` (curvature preserved).
4. Explain in 5 lines what controller_manager does at every cycle (read → update → write).
