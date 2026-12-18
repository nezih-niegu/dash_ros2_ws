#!/usr/bin/env bash
# =============================================================================
# record_run.sh - record the topics graded in each session into a rosbag2.
#   ./record_run.sh s2        (s2 | s3 | s4 | s5)
# Stop with Ctrl+C. The bag goes to ~/dashgo_bags/<session>_<date>/
# =============================================================================
set -euo pipefail
session="${1:?usage: $0 s2|s3|s4|s5}"
out="$HOME/dashgo_bags/${session}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$(dirname "$out")"
case "$session" in
  s2) topics=(/odom /cmd_vel /dashgo/control_error /tf) ;;
  s3) topics=(/cmd_vel_raw /cmd_vel /dashgo/applied_twist /odom) ;;
  s4) topics=(/odom /cmd_vel /lyapunov/V /lyapunov/V_dot /lyapunov/V_dot_measured /lyapunov/violations) ;;
  s5) topics=(/diff_drive_controller/odom /diff_drive_controller/cmd_vel /diff_drive_controller/cmd_vel_out /joint_states /tf) ;;
  *) echo "unknown session $session"; exit 1 ;;
esac
echo "Recording ${topics[*]} -> $out"
ros2 bag record -o "$out" "${topics[@]}"
