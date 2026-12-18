"""Projects 1-4: the pan-tilt head tracking a ball.

    ros2 launch dashgo_projects head.launch.py law:=book            # the book's controller
    ros2 launch dashgo_projects head.launch.py law:=pid             # P1: proper PID
    ros2 launch dashgo_projects head.launch.py reference:=estimate feedforward:=true   # P3
    ros2 launch dashgo_projects head.launch.py stamp_mode:=latest latency:=0.15         # P4
    ros2 launch dashgo_projects head.launch.py executor:=single vision_load_ms:=25      # P4
    ros2 launch dashgo_projects head.launch.py controller:=plugin    # P2: your ros2_control plugin

Add record:=true duration:=30 to get a CSV and a score card, headless:=true to skip RViz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory("dashgo_description")
    proj = get_package_share_directory("dashgo_projects")
    L = LaunchConfiguration

    args = [
        ("law", "pid", "book | pid (P1)"),
        ("controller", "node", "node: head_tracker -> joint_trajectory_controller; plugin: your controller (P2)"),
        ("reference", "detection", "detection | estimate (P3)"),
        ("feedforward", "false", "add the estimated target rate (P3)"),
        ("stamp_mode", "stamp", "latest | stamp (P4)"),
        ("executor", "groups", "single | groups | separate (P4)"),
        ("vision_load_ms", "0.0", "simulated image processing per frame (P4)"),
        ("rate_hz", "50.0", "head_tracker loop rate"),
        ("kp", "4.0", ""), ("ki", "2.0", ""), ("kd", "0.0", ""),
        ("mode", "sweep", "target motion: static | step | sweep | circle"),
        ("amplitude", "1.0", "target amplitude [m]"),
        ("period", "8.0", "target period [s]"),
        ("latency", "0.10", "camera latency [s]"),
        ("pixel_noise", "1.5", "detector noise [px] (simulated camera)"),
        ("r_pixels", "2.0", "measurement noise the Kalman filter assumes [px] (P3)"),
        ("q", "0.5", "Kalman process noise [rad^2/s^3] (P3)"),
        ("base_rotation", "0.0", "oscillate the base yaw at this peak rate [rad/s], period 4 s (P4)"),
        ("base_feedforward", "false", "cancel the base yaw rate on the pan joint (P4)"),
        ("record", "false", "write a CSV and print a score card"),
        ("duration", "30.0", "recording length [s]"),
        ("csv", "/tmp/head_run.csv", ""),
        ("headless", "false", "no RViz"),
    ]
    decl = [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]

    controllers_file = PythonExpression([
        "'", os.path.join(proj, "config", "head_plugin_controllers.yaml"), "' if '", L("controller"),
        "' == 'plugin' else '", os.path.join(desc, "config", "head_controllers.yaml"), "'"])
    robot_description = ParameterValue(Command([
        "xacro ", os.path.join(desc, "urdf", "dashgo_b1.urdf.xacro"),
        " head:=true head_controllers_file:=", controllers_file]), value_type=str)

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": robot_description}])
    cm = Node(package="controller_manager", executable="ros2_control_node",
              parameters=[controllers_file], output="screen")
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster"])
    head_ctrl = Node(package="controller_manager", executable="spawner",
                     arguments=["head_controller"],
                     condition=LaunchConfigurationEquals("controller", "node"))
    plugin_ctrl = Node(package="controller_manager", executable="spawner",
                       arguments=["head_tracking_controller"],
                       condition=LaunchConfigurationEquals("controller", "plugin"))

    base = Node(package="dashgo_sim", executable="kinematic_sim",
                parameters=[{"cmd_timeout": 1e9}])
    wheels = Node(package="dashgo_sim", executable="wheel_joint_pub")
    spin_base = Node(
        package="dashgo_projects", executable="path_publisher", name="base_spinner",
        parameters=[{"mode": "spin", "spin_rate": ParameterValue(L("base_rotation"), value_type=float)}],
        condition=IfCondition(PythonExpression([L("base_rotation"), " != 0.0"])))

    camera = Node(
        package="dashgo_sim", executable="target_camera_sim",
        parameters=[{
            "mode": L("mode"),
            "amplitude": ParameterValue(L("amplitude"), value_type=float),
            "period": ParameterValue(L("period"), value_type=float),
            "latency": ParameterValue(L("latency"), value_type=float),
            "pixel_noise": ParameterValue(L("pixel_noise"), value_type=float),
        }])
    estimator = Node(
        package="dashgo_head", executable="target_estimator",
        parameters=[os.path.join(proj, "config", "target_estimator.yaml"),
                    {"pixel_noise": ParameterValue(L("r_pixels"), value_type=float),
                     "process_noise": ParameterValue(L("q"), value_type=float)}],
        remappings=[("target_estimate", PythonExpression([
            "'/head_tracking_controller/reference' if '", L("controller"),
            "' == 'plugin' else '/target_estimate'"]))],
        condition=IfCondition(PythonExpression([
            "'", L("reference"), "' == 'estimate' or '", L("controller"), "' == 'plugin'"])))
    tracker = Node(
        package="dashgo_head", executable="head_tracker", output="screen",
        parameters=[{
            "law": L("law"), "reference": L("reference"), "stamp_mode": L("stamp_mode"),
            "feedforward": ParameterValue(L("feedforward"), value_type=bool),
            "base_feedforward": ParameterValue(L("base_feedforward"), value_type=bool),
            "executor": L("executor"),
            "vision_load_ms": ParameterValue(L("vision_load_ms"), value_type=float),
            "rate_hz": ParameterValue(L("rate_hz"), value_type=float),
            "kp": ParameterValue(L("kp"), value_type=float),
            "ki": ParameterValue(L("ki"), value_type=float),
            "kd": ParameterValue(L("kd"), value_type=float),
        }],
        remappings=[("joint_command", "/head_controller/joint_trajectory")],
        condition=LaunchConfigurationEquals("controller", "node"))
    recorder = Node(
        package="dashgo_projects", executable="head_recorder", output="screen",
        parameters=[{"duration": ParameterValue(L("duration"), value_type=float), "csv": L("csv")}],
        condition=IfCondition(L("record")))
    stop_after_record = RegisterEventHandler(
        OnProcessExit(target_action=recorder, on_exit=[EmitEvent(event=Shutdown(reason="recorded"))]),
        condition=IfCondition(L("record")))
    rviz = Node(package="rviz2", executable="rviz2",
                arguments=["-d", os.path.join(proj, "config", "head.rviz")],
                condition=UnlessCondition(L("headless")))

    return LaunchDescription(decl + [rsp, cm, jsb, head_ctrl, plugin_ctrl, base, wheels, spin_base,
                                     camera, estimator, tracker, recorder, stop_after_record, rviz])
