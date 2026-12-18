#!/usr/bin/env bash
# =============================================================================
# 01_install_ros2_jazzy.sh  -  Session 1
# Installs ROS 2 Jazzy (desktop) + everything the five Dashgo sessions need on
# Ubuntu 24.04 (Noble). Safe to run twice (idempotent).
#
#   chmod +x 01_install_ros2_jazzy.sh && ./01_install_ros2_jazzy.sh
# =============================================================================
set -euo pipefail                      # stop on errors, unset vars, failed pipes

ROS_DISTRO_TARGET="jazzy"
LOG_FILE="${HOME}/ros2_install_$(date +%Y%m%d_%H%M%S).log"

info()  { printf '\033[1;34m[INFO]\033[0m %s\n'  "$*" | tee -a "$LOG_FILE"; }
ok()    { printf '\033[1;32m[ OK ]\033[0m %s\n'  "$*" | tee -a "$LOG_FILE"; }
fail()  { printf '\033[1;31m[FAIL]\033[0m %s\n' "$*" | tee -a "$LOG_FILE"; exit 1; }

# --- 1. sanity checks ---------------------------------------------------------
[[ "$(id -u)" -ne 0 ]] || fail "Run as a normal user (the script calls sudo when needed)."
source /etc/os-release
[[ "${VERSION_CODENAME}" == "noble" ]] || fail "ROS 2 Jazzy needs Ubuntu 24.04 (noble). Found: ${PRETTY_NAME}"
ok "Ubuntu ${VERSION_ID} detected"

# --- 2. UTF-8 locale ----------------------------------------------------------
info "Configuring a UTF-8 locale"
sudo apt-get update -y
sudo apt-get install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# --- 3. ROS 2 apt repository (official ros2-apt-source package) ----------------
info "Enabling Ubuntu universe and the ROS 2 apt repository"
sudo apt-get install -y software-properties-common curl
sudo add-apt-repository -y universe
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
                           | grep -F "tag_name" | awk -F\" '{print $4}')
  [[ -n "${ROS_APT_SOURCE_VERSION}" ]] || fail "Could not query the ros-apt-source version (network?)"
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${UBUNTU_CODENAME:-${VERSION_CODENAME}}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
ok "ROS 2 repository configured"

# --- 4. packages --------------------------------------------------------------
PACKAGES=(
  "ros-${ROS_DISTRO_TARGET}-desktop"              # rclcpp/rclpy, RViz2, rqt, demos
  ros-dev-tools                                   # colcon, rosdep, vcstool
  "ros-${ROS_DISTRO_TARGET}-xacro"
  "ros-${ROS_DISTRO_TARGET}-joint-state-publisher-gui"
  "ros-${ROS_DISTRO_TARGET}-ros2-control"          # controller_manager, hardware_interface
  "ros-${ROS_DISTRO_TARGET}-ros2-controllers"      # diff_drive_controller, joint_state_broadcaster...
  "ros-${ROS_DISTRO_TARGET}-ros-gz"                # Gazebo Harmonic + ROS bridges
  "ros-${ROS_DISTRO_TARGET}-gz-ros2-control"
  "ros-${ROS_DISTRO_TARGET}-teleop-twist-keyboard"
  "ros-${ROS_DISTRO_TARGET}-rqt-plot"
  "ros-${ROS_DISTRO_TARGET}-plotjuggler-ros"
  "ros-${ROS_DISTRO_TARGET}-rmw-cyclonedds-cpp"    # a second DDS vendor (Session 1 experiment)
  # control projects (P1-P8)
  "ros-${ROS_DISTRO_TARGET}-generate-parameter-library"
  "ros-${ROS_DISTRO_TARGET}-vision-msgs"
  "ros-${ROS_DISTRO_TARGET}-behaviortree-cpp"
  "ros-${ROS_DISTRO_TARGET}-nav2-core"
  "ros-${ROS_DISTRO_TARGET}-nav2-msgs"
  "ros-${ROS_DISTRO_TARGET}-nav2-util"
  "ros-${ROS_DISTRO_TARGET}-nav2-costmap-2d"
  build-essential
  python3-pytest
)
info "Installing ${#PACKAGES[@]} packages (this takes a while)"
sudo apt-get update -y
sudo apt-get upgrade -y
sudo apt-get install -y "${PACKAGES[@]}" 2>&1 | tee -a "$LOG_FILE"

# --- 5. rosdep ----------------------------------------------------------------
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update
ok "rosdep ready"

# --- 6. smoke test ------------------------------------------------------------
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_TARGET}/setup.bash"
ros2 pkg prefix diff_drive_controller >/dev/null || fail "diff_drive_controller missing"
ok "ROS 2 ${ROS_DISTRO} installed. Log: ${LOG_FILE}"
echo "Next: ./02_setup_bashrc.sh  then open a NEW terminal."
