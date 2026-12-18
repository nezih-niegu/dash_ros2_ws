"""Session 2b: the SAME topic controller driving ros2_control (mock hardware).

controller_manager + joint_state_broadcaster + diff_drive_controller, with
mock_components/GenericSystem as hardware. Swap the hardware plugin and this
becomes a real robot; the controller node does not change.

ros2 launch dashgo_bringup s2_ros2_control_mock.launch.py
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
    controllers = PathJoinSubstitution([desc, "config", "dashgo_controllers.yaml"])
    robot_description = ParameterValue(Command([
        "xacro ", PathJoinSubstitution([desc, "urdf", "dashgo_b1.urdf.xacro"]),
        " use_ros2_control:=true sim_mode:=mock"]), value_type=str)
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("controller", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        # controller_manager reads the URDF from /robot_description (Jazzy style)
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster"]),
        Node(package="controller_manager", executable="spawner",
             arguments=["diff_drive_controller", "--param-file", controllers]),
        Node(package="dashgo_control", executable="go_to_goal", output="screen",
             parameters=[PathJoinSubstitution([ctrl, "config", "go_to_goal.yaml"]),
                         {"cmd_vel_stamped": True}],
             remappings=[("cmd_vel", "/diff_drive_controller/cmd_vel"),
                         ("odom", "/diff_drive_controller/odom")],
             condition=IfCondition(arg("controller"))),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "control.rviz"])],
             condition=IfCondition(arg("rviz"))),
    ])
