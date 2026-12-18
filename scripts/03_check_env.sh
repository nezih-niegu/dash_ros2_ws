#!/usr/bin/env bash
# =============================================================================
# 03_check_env.sh  -  Session 1 "doctor": verifies the environment before class.
#   ./03_check_env.sh
# Exit code = number of failed checks (0 = all good), so it can be used in CI.
# =============================================================================
set -uo pipefail
fails=0
check() {  # check "description" command...
  local desc="$1"; shift
  if "$@" >/dev/null 2>&1; then printf '  \033[32m✔\033[0m %s\n' "$desc"
  else printf '  \033[31m✘\033[0m %s\n' "$desc"; fails=$((fails + 1)); fi
}

echo "== System"
check "Ubuntu 24.04"                   grep -q 'VERSION_ID="24.04"' /etc/os-release
check "ROS_DISTRO is jazzy"            test "${ROS_DISTRO:-}" = "jazzy"
check "ROS_DOMAIN_ID set (${ROS_DOMAIN_ID:-unset})" test -n "${ROS_DOMAIN_ID:-}"
check "RMW: ${RMW_IMPLEMENTATION:-default (rmw_fastrtps_cpp)}" true

echo "== Packages"
for p in rclpy robot_state_publisher xacro rviz2 controller_manager diff_drive_controller \
         joint_state_broadcaster gz_ros2_control ros_gz_sim teleop_twist_keyboard \
         joint_trajectory_controller generate_parameter_library vision_msgs behaviortree_cpp \
         nav2_core nav2_msgs; do
  check "$p" ros2 pkg prefix "$p"
done

echo "== Workspace"
check "dashgo packages built"          ros2 pkg prefix dashgo_bringup
check "project packages built"         ros2 pkg prefix dashgo_nav
check "xacro model expands"            bash -c 'xacro "$(ros2 pkg prefix dashgo_description)/share/dashgo_description/urdf/dashgo_b1.urdf.xacro" | check_urdf /dev/stdin'

echo "== DDS discovery (talker -> listener, 6 s)"
timeout 6 ros2 run demo_nodes_cpp talker >/dev/null 2>&1 &
if timeout 6 ros2 topic echo --once /chatter >/dev/null 2>&1; then
  printf '  \033[32m✔\033[0m nodes discover each other\n'
else
  printf '  \033[31m✘\033[0m no discovery: check firewall / ROS_DOMAIN_ID / multicast (ros2 multicast receive)\n'
  fails=$((fails + 1))
fi
wait 2>/dev/null

echo; [[ $fails -eq 0 ]] && echo "All checks passed." || echo "$fails check(s) failed."
exit "$fails"
