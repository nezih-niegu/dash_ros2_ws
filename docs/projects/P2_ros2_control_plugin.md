# P2 · The loop as a ros2_control controller

**Book code:** the same `HeadController`, but its *architecture*: a node that sends trajectories
to another controller (`head_controller`, a `joint_trajectory_controller`) through topics. Two
loops, two clocks, DDS in between.

**You will:** move the head loop inside `controller_manager` as a plugin, the way every
controller in `ros2_controllers` is written, and test it without any hardware.

## 1. Why a plugin

| | Node (P1) | Controller plugin (P2) |
|---|---|---|
| Who calls the law | a ROS timer in your process | `controller_manager`, every cycle of its real-time loop |
| Period | whatever the executor manages (P4 measures it) | fixed: `update_rate: 100` |
| Path to the motors | topic → JTC → hardware interface | directly on the hardware interface |
| Delay added | DDS + the JTC's own trajectory | none |
| Swap mock / Gazebo / real hardware | change topics | change the `<hardware>` plugin in the URDF |

The real-time loop of `controller_manager` is

  read() → update() of every active controller → write()

so `update(time, period)` gets an exact `period` and its output reaches the joints in the
same cycle.

## 2. The maths, unchanged

The head joints are **position** interfaces. A speed u from the PID is integrated by the
controller itself:

  q_cmd = q + u · T,  T = period

so the plant is still y′ = u (Project 1). The reference comes from the Kalman filter of Project 3
(`TargetEstimate`: bearing and bearing rate, stamped at capture time). The controller predicts it
to the current time and adds the rate as feed-forward:

  r = pan + pan_rate · (t − t_stamp),  u = PID(r, q) + pan_rate

## 3. The standard

* **`controller_interface::ControllerInterface`**: `on_init`, `command_interface_configuration`
  (`head_pan_joint/position`, `head_tilt_joint/position`), `state_interface_configuration`,
  `on_configure`, `on_activate`, `on_deactivate`, `update`.
* **`generate_parameter_library`**: the parameters are written once in
  `src/head_tracking_controller_parameters.yaml` with types, defaults, bounds and
  `fixed_size<>` validators. The library generates the C++ struct, the declarations and the
  validation. In `update()`, `param_listener_->is_old(params_)` picks up `ros2 param set`.
* **Real-time rules in `update()`**: no blocking, no memory allocation, no logging at full rate.
  * The reference crosses from the subscription thread through a
    `realtime_tools::RealtimeThreadSafeBox<Reference>` (`set()` in the callback,
    `try_get()` in `update()`: never waits; if the box is busy, use last cycle's value).
  * The state goes out with a `RealtimePublisher` (`try_publish()`), into a message
    preallocated in `on_configure`.
  * `get_optional()` on state interfaces and `set_value()` on command interfaces can fail
    when another thread holds them: keep the last value, skip the cycle, never wait.
* **pluginlib**: `PLUGINLIB_EXPORT_CLASS(...)` in the source, `dashgo_head_controller.xml`, and
  `pluginlib_export_plugin_description_file(controller_interface ...)` in CMake.
* **Tests without a robot**: the test creates `StateInterface`/`CommandInterface` objects,
  loans them to the controller, calls `update()` and copies command → state (a mock joint).

## 4. Tasks

1. Read `head_tracking_controller.cpp`. Write the TODO in `update()` (prediction, PID,
   feed-forward) until `colcon test --packages-select dashgo_head_controller` passes 5/5.
2. Run it:
   ```bash
   ros2 launch dashgo_projects head.launch.py controller:=plugin record:=true duration:=30
   ros2 control list_controllers          # head_tracking_controller ... active
   ros2 topic echo /head_tracking_controller/controller_state --field dof_states
   ros2 param set /head_tracking_controller kp 8.0
   ```
3. Turn the feed-forward off (`ros2 param set /head_tracking_controller feedforward false`)
   and compare the score card.
4. Add a `ki` term and an anti-windup test of your own to the gmock test file.

## 5. Expected response

| Run | Tracking error (sweep, 26 s) |
|---|---|
| plugin, k_p = 4, feed-forward on, 100 Hz | RMS 1.3°, max 7.0° |
| node + JTC, same law (P3) | RMS 3.0°, max 4.2° |

`test_head_tracking_controller`: 5/5 (claims the interfaces, reaches a fixed bearing,
feed-forward removes the ramp error, holds when the reference is stale, respects the limits).

## 6. Questions

1. Which three things may `update()` never do, and why?
2. What happens to the head if the estimator stops publishing? Which test checks it?
3. Why is the joint commanded in position with q + u·T instead of in velocity? What would change
   with a `velocity` command interface?
4. `controller_manager` runs at 100 Hz, detections arrive at 30 Hz. What does the controller do
   in the cycles between two detections?
5. List the files you must touch to make the controller loadable by `controller_manager`.

## Toward the visual servo (P8)

In the capstone the head runs under ros2_control: the head tracker sends position commands to the joint trajectory controller and reads the pan and tilt angles back from `joint_states`. Those angles are needed twice: the bearing of the ball is the pan angle plus the bearing in the picture, and tf2 needs them to place the camera in `odom`.
