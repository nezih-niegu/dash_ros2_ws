"""Session 3: teleoperation through a discretised command shaper.

Terminal 1:
  ros2 launch dashgo_bringup s3_teleop.launch.py method:=zoh sample_time:=0.02 \\
       integrator:=euler motor_tau:=0.15
Terminal 2 (needs a real keyboard, so it is not started by the launch file):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw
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
    robot_description = ParameterValue(
        Command(["xacro ", PathJoinSubstitution([desc, "urdf", "dashgo_b1.urdf.xacro"])]),
        value_type=str)
    a = LaunchConfiguration

    def f(name):
        return ParameterValue(a(name), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("method", default_value="zoh",
                              description="none|euler|backward|tustin|zoh|slew"),
        DeclareLaunchArgument("tau", default_value="0.3"),
        DeclareLaunchArgument("sample_time", default_value="0.02",
                              description="period of the shaper AND the simulator"),
        DeclareLaunchArgument("integrator", default_value="euler",
                              description="euler|midpoint|rk4|exact"),
        DeclareLaunchArgument("motor_tau", default_value="0.15"),
        DeclareLaunchArgument("motor_discretization", default_value="zoh"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="dashgo_sim", executable="kinematic_sim", output="screen",
             parameters=[{"integrator": a("integrator"), "sample_time": f("sample_time"),
                          "motor_tau": f("motor_tau"),
                          "motor_discretization": a("motor_discretization"),
                          "cmd_timeout": 1.0}]),
        Node(package="dashgo_sim", executable="wheel_joint_pub"),
        Node(package="dashgo_control", executable="cmd_shaper", output="screen",
             parameters=[{"method": a("method"), "tau": f("tau"),
                          "sample_time": f("sample_time")}]),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "sim.rviz"])],
             condition=IfCondition(a("rviz"))),
    ])
