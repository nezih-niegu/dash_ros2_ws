"""Session 4: Lyapunov controller on the kinematic Dashgo.

ros2 launch dashgo_bringup s4_lyapunov.launch.py mode:=pose
ros2 launch dashgo_bringup s4_lyapunov.launch.py mode:=naive
Plot:  ros2 run rqt_plot rqt_plot /lyapunov/V/data /lyapunov/V_dot_measured/data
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
    a = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("mode", default_value="pose", description="point|pose|naive"),
        DeclareLaunchArgument("control_rate", default_value="50.0"),
        DeclareLaunchArgument("integrator", default_value="rk4"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="dashgo_sim", executable="kinematic_sim", output="screen",
             parameters=[{"integrator": a("integrator"), "sample_time": 0.01}]),
        Node(package="dashgo_sim", executable="wheel_joint_pub"),
        Node(package="dashgo_control", executable="lyapunov_controller", output="screen",
             parameters=[PathJoinSubstitution([ctrl, "config", "lyapunov.yaml"]),
                         {"mode": a("mode"),
                          "control_rate": ParameterValue(a("control_rate"), value_type=float)}]),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "sim.rviz"])],
             condition=IfCondition(a("rviz"))),
    ])
