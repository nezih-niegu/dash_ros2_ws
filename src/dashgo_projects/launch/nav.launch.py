"""Projects 5-8: the Dashgo with a 2D lidar in a simulated world.

    ros2 launch dashgo_projects nav.launch.py project:=vff world:=u_trap goal:="[4.0, 0.0, 1.0]"   # P5
    ros2 launch dashgo_projects nav.launch.py project:=vff law:=book world:=corridor               # P5
    ros2 launch dashgo_projects nav.launch.py project:=bumpgo variant:=book world:=arena           # P6
    ros2 launch dashgo_projects nav.launch.py project:=pursuit shape:=square lookahead:=0.6       # P7
    ros2 launch dashgo_projects nav.launch.py project:=patrol world:=patrol                       # P8

Add record:=true duration:=60 for a CSV and a score card, headless:=true to skip RViz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import (Command, EqualsSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory("dashgo_description")
    proj = get_package_share_directory("dashgo_projects")
    L = LaunchConfiguration
    f = lambda n: ParameterValue(L(n), value_type=float)  # noqa: E731

    args = [
        ("project", "vff", "vff | bumpgo | pursuit | patrol"),
        ("world", "arena", "arena | u_trap | corridor | posts | patrol"),
        ("x0", "0.0", ""), ("y0", "0.0", ""), ("theta0", "0.0", ""),
        ("law", "khatib", "P5: book | khatib"),
        ("goal", "[0.0, 0.0, 0.0]", "P5: [x, y, use] (use > 0 to set a goal)"),
        ("k_rep", "0.05", "P5: repulsive gain"),
        ("variant", "hybrid", "P6: book | hybrid"),
        ("near_on", "0.6", "P6: hysteresis, obstacle 'near' below [m]"),
        ("near_off", "0.8", "P6: hysteresis, 'clear' again above [m]"),
        ("shape", "square", "P7: square | figure8 | slalom"),
        ("size", "2.0", "P7: path size [m]"),
        ("lookahead", "0.6", "P7: pure pursuit lookahead [m]"),
        ("v_desired", "0.3", "P7: cruise speed [m/s]"),
        ("safety", "true", "P7/P8: obstacle safety layer"),
        ("motor_tau", "0.0", "first-order lag of the base [s]"),
        ("record", "false", ""), ("duration", "60.0", ""), ("csv", "/tmp/nav_run.csv", ""),
        ("headless", "false", ""),
    ]
    decl = [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
    is_ = lambda p: IfCondition(EqualsSubstitution(L("project"), p))  # noqa: E731
    world_file = PathJoinSubstitution([proj, "worlds", PythonExpression(["'", L("world"), ".yaml'"])])

    robot_description = ParameterValue(Command([
        "xacro ", os.path.join(desc, "urdf", "dashgo_b1.urdf.xacro"), " lidar:=true"]), value_type=str)
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="dashgo_sim", executable="kinematic_sim",
             parameters=[{"cmd_vel_stamped": True, "x0": f("x0"), "y0": f("y0"),
                          "theta0": f("theta0"), "motor_tau": f("motor_tau")}]),
        Node(package="dashgo_sim", executable="wheel_joint_pub"),
        Node(package="dashgo_sim", executable="lidar_sim", parameters=[{"world_file": world_file}]),
        # P5
        Node(package="dashgo_nav", executable="vff_node", output="screen", condition=is_("vff"),
             parameters=[{"law": L("law"), "k_rep": f("k_rep")}]),
        Node(package="dashgo_projects", executable="path_publisher", name="goal_publisher",
             condition=is_("vff"), parameters=[{"mode": "goal", "goal": L("goal")}]),
        # P6
        Node(package="dashgo_nav", executable="bumpgo_fsm", output="screen", condition=is_("bumpgo"),
             parameters=[{"variant": L("variant"), "near_on": f("near_on"), "near_off": f("near_off")}]),
        # P7 / P8
        Node(package="dashgo_nav", executable="path_follower", output="screen",
             condition=IfCondition(PythonExpression(["'", L("project"), "' in ('pursuit', 'patrol')"])),
             parameters=[{"lookahead": f("lookahead"), "v_desired": f("v_desired"),
                          "safety": ParameterValue(L("safety"), value_type=bool),
                          "follow_topic": PythonExpression(["'", L("project"), "' == 'pursuit'"])}]),
        Node(package="dashgo_projects", executable="path_publisher", condition=is_("pursuit"),
             parameters=[{"mode": "path", "shape": L("shape"), "size": f("size")}]),
        Node(package="dashgo_nav", executable="patrol_bt", output="screen", condition=is_("patrol"),
             parameters=[os.path.join(proj, "config", "patrol.yaml"),
                         {"duration": PythonExpression([L("duration"), " - 1.0 if '", L("record"),
                                                        "' == 'true' else 0.0"])}]),
    ]
    recorder = Node(package="dashgo_projects", executable="nav_recorder", output="screen",
                    condition=IfCondition(L("record")),
                    parameters=[{"duration": f("duration"), "csv": L("csv"), "goal": L("goal")}])
    stop = RegisterEventHandler(
        OnProcessExit(target_action=recorder, on_exit=[EmitEvent(event=Shutdown(reason="recorded"))]),
        condition=IfCondition(L("record")))
    rviz = Node(package="rviz2", executable="rviz2",
                arguments=["-d", os.path.join(proj, "config", "nav.rviz")],
                condition=UnlessCondition(L("headless")))
    return LaunchDescription(decl + nodes + [recorder, stop, rviz])
