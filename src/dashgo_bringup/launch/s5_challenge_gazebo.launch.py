"""Session 5 challenge in Gazebo Harmonic, driven through ros2_control.

The nervous 91 kg passenger (T-pose) stands on the Dashgo and cannot balance
himself. Your controller must keep him upright and deliver him to the targets.

ros2 launch dashgo_bringup s5_challenge_gazebo.launch.py
ros2 launch dashgo_bringup s5_challenge_gazebo.launch.py challenge_file:=$HOME/my_gains.yaml
ros2 launch dashgo_bringup s5_challenge_gazebo.launch.py controller:=false   (free fall / identification)
ros2 launch dashgo_bringup s5_challenge_gazebo.launch.py mode:=practice payload_mass:=50.0
       (warm-up: box payload + Lyapunov waypoint mission, no passenger)

Pipeline:
  passenger_challenge --TwistStamped--> /diff_drive_controller/cmd_vel
  diff_drive_controller (limits + inverse kinematics) --> wheel velocity commands
  gz_ros2_control (GazeboSimSystem) --> Gazebo physics: robot + passenger on springs
  joint_state_broadcaster --> /joint_states (wheels + passenger lean) --> passenger_challenge
  nervous_passenger --/passenger/*_torque--> ros_gz_bridge --> ApplyJointForce (his pushes)
"""
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare("dashgo_description")
    ctrl = FindPackageShare("dashgo_control")
    bring = FindPackageShare("dashgo_bringup")
    a = LaunchConfiguration
    passenger_mode = PythonExpression(["'", a("mode"), "' == 'passenger'"])
    run_challenge = PythonExpression(["'", a("mode"), "' == 'passenger' and '",
                                      a("controller"), "' == 'true'"])
    run_mission = PythonExpression(["'", a("mode"), "' == 'practice' and '",
                                    a("controller"), "' == 'true'"])

    robot_description = ParameterValue(Command([
        "xacro ", PathJoinSubstitution([desc, "urdf", "dashgo_b1.urdf.xacro"]),
        " use_ros2_control:=true sim_mode:=gazebo",
        " passenger:=", PythonExpression(["'true' if '", a("mode"), "' == 'passenger' else 'false'"]),
        " payload_mass:=", a("payload_mass"),
        " controllers_file:=", a("controllers_file")]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
        launch_arguments={"gz_args": [PythonExpression(
            ["'-r -s ' if '", a("headless"), "' == 'true' else '-r '"]),
            PathJoinSubstitution([desc, "worlds", "dashgo_arena.sdf"])],
            "on_exit_shutdown": "true"}.items())

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", "dashgo_b1", "-z", "0.01"])
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster"])
    ddc = Node(package="controller_manager", executable="spawner",
               arguments=["diff_drive_controller"])
    sim_time = {"use_sim_time": True}
    remaps = [("cmd_vel", "/diff_drive_controller/cmd_vel"),
              ("odom", "/diff_drive_controller/odom")]

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="passenger", description="passenger | practice"),
        DeclareLaunchArgument("controller", default_value="true",
                              description="false = nobody balances him (free fall test)"),
        DeclareLaunchArgument("payload_mass", default_value="0.0",
                              description="box payload [kg], practice mode"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("push_torque", default_value="45.0"),
        DeclareLaunchArgument("seed", default_value="7"),
        DeclareLaunchArgument("challenge_file",
                              default_value=PathJoinSubstitution([ctrl, "config", "passenger_challenge.yaml"])),
        DeclareLaunchArgument("mission_file",
                              default_value=PathJoinSubstitution([ctrl, "config", "mission.yaml"])),
        DeclareLaunchArgument("controllers_file",
                              default_value=PathJoinSubstitution([desc, "config", "dashgo_controllers.yaml"])),
        # let Gazebo resolve package://dashgo_description/meshes/...
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", PathJoinSubstitution([desc, ".."])),
        gz,
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": PathJoinSubstitution([bring, "config", "passenger_bridge.yaml"])}]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
        Node(package="dashgo_sim", executable="nervous_passenger", output="screen",
             parameters=[sim_time, {"push_torque": ParameterValue(a("push_torque"), value_type=float),
                                    "seed": ParameterValue(a("seed"), value_type=int)}],
             condition=IfCondition(passenger_mode)),
        Node(package="dashgo_control", executable="passenger_challenge", output="screen",
             parameters=[a("challenge_file"), sim_time], remappings=remaps,
             condition=IfCondition(run_challenge)),
        Node(package="dashgo_control", executable="mission", output="screen",
             parameters=[a("mission_file"), sim_time,
                         {"passenger": False,
                          "payload_mass": ParameterValue(a("payload_mass"), value_type=float)}],
             remappings=remaps, condition=IfCondition(run_mission)),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "control.rviz"])],
             parameters=[sim_time], condition=IfCondition(a("rviz"))),
    ])
