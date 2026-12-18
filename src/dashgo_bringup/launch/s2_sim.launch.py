"""Session 2 (and base for S3/S4): kinematic Dashgo + RViz2 (+ optional go-to-goal).

ros2 launch dashgo_bringup s2_sim.launch.py
ros2 launch dashgo_bringup s2_sim.launch.py controller:=false rviz:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare("dashgo_description")
    ctrl = FindPackageShare("dashgo_control")
    robot_description = ParameterValue(
        Command(["xacro ", PathJoinSubstitution([desc, "urdf", "dashgo_b1.urdf.xacro"])]),
        value_type=str)
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("controller", default_value="true"),
        DeclareLaunchArgument("integrator", default_value="euler"),
        DeclareLaunchArgument("sample_time", default_value="0.02"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="dashgo_sim", executable="kinematic_sim", output="screen",
             parameters=[{"integrator": arg("integrator"),
                          "sample_time": ParameterValue(arg("sample_time"), value_type=float)}]),
        Node(package="dashgo_sim", executable="wheel_joint_pub"),
        Node(package="dashgo_control", executable="go_to_goal", output="screen",
             parameters=[PathJoinSubstitution([ctrl, "config", "go_to_goal.yaml"])],
             condition=IfCondition(arg("controller"))),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "sim.rviz"])],
             condition=IfCondition(arg("rviz"))),
    ])
