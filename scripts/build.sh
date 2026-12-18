#!/usr/bin/env bash
# =============================================================================
# build.sh - build / clean / test the workspace.
#   ./build.sh            build everything
#   ./build.sh -c         clean build (removes build/ install/ log/)
#   ./build.sh -t         build and run the unit tests
#   ./build.sh -p dashgo_control   build one package (repeat -p for more)
# =============================================================================
set -euo pipefail
cd "$(dirname "$0")/.."            # workspace root, wherever you call it from

clean=false; test=false; pkgs=()
while getopts "ctp:h" opt; do
  case "$opt" in
    c) clean=true ;;
    t) test=true ;;
    p) pkgs+=("$OPTARG") ;;
    h|*) grep '^#  ' "$0"; exit 0 ;;
  esac
done

source /opt/ros/jazzy/setup.bash
$clean && { echo "Cleaning..."; rm -rf build install log; }
rosdep install --from-paths src --ignore-src -y -r || true
args=(--symlink-install)
(( ${#pkgs[@]} )) && args+=(--packages-select "${pkgs[@]}")
colcon build "${args[@]}"
source install/setup.bash
if $test; then
  colcon test "${pkgs[@]/#/--packages-select=}" --event-handlers console_direct+
  colcon test-result --verbose
fi
echo "Done. Run:  source install/setup.bash"
