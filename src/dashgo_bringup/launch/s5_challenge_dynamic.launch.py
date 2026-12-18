"""Session 5 (no-GPU fallback): same challenge with the light-weight dynamic simulator.

The dynamic_sim node is named diff_drive_controller and reads the same YAML, so
your controller and parameter files work unchanged. Use it to iterate fast,
then validate in Gazebo (the real exam).

ros2 launch dashgo_bringup s5_challenge_dynamic.launch.py
ros2 launch dashgo_bringup s5_challenge_dynamic.launch.py controller:=false
ros2 launch dashgo_bringup s5_challenge_dynamic.launch.py mode:=practice payload_mass:=50.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare("dashgo_description")
    ctrl = FindPackageShare("dashgo_control")
    a = LaunchConfiguration
    is_passenger = PythonExpression(["'", a("mode"), "' == 'passenger'"])
    run_challenge = PythonExpression(["'", a("mode"), "' == 'passenger' and '",
                                      a("controller"), "' == 'true'"])
    run_mission = PythonExpression(["'", a("mode"), "' == 'practice' and '",
                                    a("controller"), "' == 'true'"])
    robot_description = ParameterValue(Command([
        "xacro ", PathJoinSubstitution([desc, "urdf", "dashgo_b1.urdf.xacro"]),
        " passenger:=", PythonExpression(["'true' if '", a("mode"), "' == 'passenger' else 'false'"]),
        " payload_mass:=", a("payload_mass")]), value_type=str)
    remaps = [("cmd_vel", "/diff_drive_controller/cmd_vel"),
              ("odom", "/diff_drive_controller/odom")]
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="passenger", description="passenger | practice"),
        DeclareLaunchArgument("controller", default_value="true"),
        DeclareLaunchArgument("payload_mass", default_value="0.0"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("push_torque", default_value="45.0"),
        DeclareLaunchArgument("seed", default_value="7"),
        DeclareLaunchArgument("challenge_file",
                              default_value=PathJoinSubstitution([ctrl, "config", "passenger_challenge.yaml"])),
        DeclareLaunchArgument("mission_file",
                              default_value=PathJoinSubstitution([ctrl, "config", "mission.yaml"])),
        DeclareLaunchArgument("controllers_file",
                              default_value=PathJoinSubstitution([desc, "config", "dashgo_controllers.yaml"])),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        # node named diff_drive_controller, loads the SAME controller YAML
        Node(package="dashgo_sim", executable="dynamic_sim", output="screen",
             parameters=[a("controllers_file"),
                         {"payload_mass": ParameterValue(a("payload_mass"), value_type=float),
                          "passenger": ParameterValue(is_passenger, value_type=bool)}]),
        Node(package="dashgo_sim", executable="nervous_passenger", output="screen",
             parameters=[{"push_torque": ParameterValue(a("push_torque"), value_type=float),
                          "seed": ParameterValue(a("seed"), value_type=int)}],
             condition=IfCondition(is_passenger)),
        Node(package="dashgo_control", executable="passenger_challenge", output="screen",
             parameters=[a("challenge_file")], remappings=remaps,
             condition=IfCondition(run_challenge)),
        Node(package="dashgo_control", executable="mission", output="screen",
             parameters=[a("mission_file"),
                         {"passenger": False,
                          "payload_mass": ParameterValue(a("payload_mass"), value_type=float)}],
             remappings=remaps, condition=IfCondition(run_mission)),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "control.rviz"])],
             condition=IfCondition(a("rviz"))),
    ])
