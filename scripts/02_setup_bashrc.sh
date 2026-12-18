#!/usr/bin/env bash
# =============================================================================
# 02_setup_bashrc.sh  -  Session 1
# Adds a guarded ROS 2 block to ~/.bashrc: sourcing, DDS settings, aliases and
# helper functions. Running it again replaces the block (no duplicates).
#
#   ./02_setup_bashrc.sh [domain_id] [workspace_path]
#   ./02_setup_bashrc.sh 17 ~/dashgo_ros2_ws
# =============================================================================
set -euo pipefail

DOMAIN_ID="${1:-$(( RANDOM % 100 + 1 ))}"     # 1..100: avoid clashing with classmates
WS="${2:-$HOME/dashgo_ros2_ws}"
BASHRC="$HOME/.bashrc"
BEGIN="# >>> dashgo ros2 >>>"
END="# <<< dashgo ros2 <<<"

[[ "$DOMAIN_ID" =~ ^[0-9]+$ ]] && (( DOMAIN_ID <= 101 )) || { echo "domain id must be 0..101"; exit 1; }

cp "$BASHRC" "$BASHRC.bak.$(date +%s)"            # always keep a backup
sed -i "/$BEGIN/,/$END/d" "$BASHRC"               # remove an older block

cat >> "$BASHRC" <<BLOCK
$BEGIN
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash 2>/dev/null

# --- DDS / middleware -------------------------------------------------------
export ROS_DOMAIN_ID=$DOMAIN_ID               # robots/PCs talk only inside the same domain
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET   # LOCALHOST to stay on this PC only
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp    # try rmw_cyclonedds_cpp in Session 1
export RCUTILS_COLORIZED_OUTPUT=1

# --- shortcuts ---------------------------------------------------------------
export DASHGO_WS="$WS"
alias cw='cd "\$DASHGO_WS"'
alias cs='cd "\$DASHGO_WS/src"'
alias sws='source "\$DASHGO_WS/install/setup.bash"'
cb() {  # colcon build [package ...]
  (cd "\$DASHGO_WS" && if [ \$# -gt 0 ]; then colcon build --symlink-install --packages-select "\$@";
   else colcon build --symlink-install; fi) && source "\$DASHGO_WS/install/setup.bash"
}
rosenv() { env | grep -E '^(ROS|RMW|AMENT_PREFIX)' | sort; }
$END
BLOCK

echo "ROS block written to $BASHRC (domain $DOMAIN_ID, workspace $WS)."
echo "Open a new terminal or run:  source ~/.bashrc"
