"""Session 1: show the Dashgo B1 model in RViz2 and move its wheels by hand.

ros2 launch dashgo_description display.launch.py
ros2 launch dashgo_description display.launch.py gui:=false
ros2 launch dashgo_description display.launch.py passenger:=true   (Session 5: pose him with the sliders)
ros2 launch dashgo_description display.launch.py model:=dashgo_b1_broken.urdf   (Session 1 practice)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("dashgo_description")
    xacro_file = PathJoinSubstitution([pkg, "urdf", LaunchConfiguration("model")])
    rviz_file = PathJoinSubstitution([pkg, "rviz", "model.rviz"])
    gui = LaunchConfiguration("gui")
    payload = LaunchConfiguration("payload_mass")
    passenger = LaunchConfiguration("passenger")

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " payload_mass:=", payload, " passenger:=", passenger]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="dashgo_b1.urdf.xacro",
                              description="file in dashgo_description/urdf (try dashgo_b1_broken.urdf)"),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Start joint_state_publisher_gui (sliders)"),
        DeclareLaunchArgument("payload_mass", default_value="0.0"),
        DeclareLaunchArgument("passenger", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(gui)),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             condition=UnlessCondition(gui)),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_file]),
    ])
