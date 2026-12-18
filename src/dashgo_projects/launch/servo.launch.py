"""Capstone (P8): find an object in the field with the camera and drive to it.

    ros2 launch dashgo_projects servo.launch.py object:="[3.5, -1.2]"              # in view at start
    ros2 launch dashgo_projects servo.launch.py object:="[5.0, 3.0]"               # hidden: search
    ros2 launch dashgo_projects servo.launch.py mode:=pbvs localizer:=fused
    ros2 launch dashgo_projects servo.launch.py stamp_mode:=stamp base_feedforward:=false   # P4 off

The whole pipeline, one node per project:
  camera + detector sim -> target_estimator (P3) -> head_tracker (P1, P4: fixation, scan when lost)
                        -> object_localizer (P3/P4: ray x floor, Kalman in odom)
  lidar sim -> path_follower (P7 + P5 safety) <- find_and_reach behaviour tree (P6, P8)
                        -> visual_servo (Lyapunov law, IBVS or PBVS, action server)
Add record:=true for a CSV and a score card, headless:=true to skip RViz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory("dashgo_description")
    proj = get_package_share_directory("dashgo_projects")
    L = LaunchConfiguration
    f = lambda n: ParameterValue(L(n), value_type=float)  # noqa: E731
    b = lambda n: ParameterValue(L(n), value_type=bool)  # noqa: E731
    servo_cfg = os.path.join(proj, "config", "servo.yaml")

    args = [
        ("object", "[3.5, -1.2]", "object position [x, y] in odom"),
        ("world", "field", "world YAML in dashgo_projects/worlds"),
        ("mode", "ibvs", "ibvs | pbvs"),
        ("localizer", "ground", "ground | size | fused (object_localizer)"),
        ("stamp_mode", "fixed_frame", "head_tracker: latest | stamp | fixed_frame (P4)"),
        ("base_feedforward", "true", "head_tracker: cancel the base yaw rate (P4)"),
        ("latency", "0.10", "camera latency [s]"),
        ("timeout", "150.0", "give up after [s]"),
        ("record", "false", ""), ("csv", "/tmp/servo_run.csv", ""), ("headless", "false", ""),
    ]
    decl = [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
    world_file = PathJoinSubstitution([proj, "worlds", PythonExpression(["'", L("world"), ".yaml'"])])
    obj3 = PythonExpression(["str(", L("object"), "[:2] + [0.08])"])     # ball on the floor
    obj_use = PythonExpression(["str(", L("object"), "[:2] + [1.0])"])

    robot_description = ParameterValue(Command([
        "xacro ", os.path.join(desc, "urdf", "dashgo_b1.urdf.xacro"), " head:=true lidar:=true"]), value_type=str)
    head_ctrl = os.path.join(desc, "config", "head_controllers.yaml")
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node", parameters=[head_ctrl]),
        Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"]),
        Node(package="controller_manager", executable="spawner", arguments=["head_controller"]),
        Node(package="dashgo_sim", executable="kinematic_sim", parameters=[{"cmd_vel_stamped": True}]),
        Node(package="dashgo_sim", executable="wheel_joint_pub"),
        Node(package="dashgo_sim", executable="lidar_sim", parameters=[{"world_file": world_file}]),
        Node(package="dashgo_sim", executable="target_camera_sim", parameters=[{
            "mode": "static", "center": obj3, "radius": 0.08, "latency": f("latency"),
            "pixel_noise": 1.5, "size_noise": 0.05, "max_range": 6.0, "world_file": world_file}]),
        Node(package="dashgo_head", executable="target_estimator",
             parameters=[os.path.join(proj, "config", "target_estimator.yaml"),
                         {"pixel_noise": 2.0, "process_noise": 0.5}]),
        Node(package="dashgo_head", executable="head_tracker", output="screen", parameters=[{
            "law": "pid", "reference": "estimate", "feedforward": True, "kp": 4.0, "ki": 0.0,
            "stamp_mode": L("stamp_mode"), "base_feedforward": b("base_feedforward"),
            "executor": "groups", "scan_when_lost": True}],
             remappings=[("joint_command", "/head_controller/joint_trajectory")]),
        Node(package="dashgo_head", executable="object_localizer", parameters=[servo_cfg, {"method": L("localizer")}]),
        Node(package="dashgo_nav", executable="path_follower", parameters=[{"safety": True, "follow_topic": False}]),
        Node(package="dashgo_nav", executable="visual_servo", output="screen", parameters=[servo_cfg]),
    ]
    bt = Node(package="dashgo_nav", executable="servo_bt", output="screen",
              parameters=[servo_cfg, {"mode": L("mode"), "timeout": f("timeout")}])
    recorder = Node(package="dashgo_projects", executable="nav_recorder", output="screen",
                    condition=IfCondition(L("record")),
                    parameters=[{"duration": PythonExpression([L("timeout"), " + 30.0"]), "csv": L("csv"),
                                 "object": obj_use}])
    # when the mission ends, give the robot two seconds to settle and stop everything
    stop = RegisterEventHandler(OnProcessExit(target_action=bt, on_exit=[
        TimerAction(period=2.0, actions=[EmitEvent(event=Shutdown(reason="mission over"))])]))
    rviz = Node(package="rviz2", executable="rviz2",
                arguments=["-d", os.path.join(proj, "config", "nav.rviz")], condition=UnlessCondition(L("headless")))
    return LaunchDescription(decl + nodes + [bt, recorder, stop, rviz])
