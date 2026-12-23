#!/usr/bin/env bash
# System packages for phases 4 to 6, on Ubuntu 26.04. Run once: bash scripts/setup_system.sh
# Repository steps follow the ROS 2 Lyrical "Installing on Ubuntu" guide.
set -euo pipefail

. /etc/os-release
[ "$VERSION_ID" = "26.04" ] || { echo "Written for Ubuntu 26.04, found $VERSION_ID" >&2; exit 1; }

sudo apt-get update
sudo apt-get install -y software-properties-common curl
sudo add-apt-repository -y universe

version=$(curl -fsSL -o /dev/null -w '%{url_effective}' \
  https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
deb=$(mktemp --suffix=.deb)
curl -fsSL -o "$deb" "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.${VERSION_CODENAME}_all.deb"
sudo dpkg -i "$deb"
rm -f "$deb"
sudo apt-get update

# ROS 2, Gazebo Jetty (through ros_gz), ros2_control, MoveIt 2
sudo apt-get install -y ros-dev-tools \
  ros-lyrical-ros-base ros-lyrical-rviz2 ros-lyrical-xacro \
  ros-lyrical-robot-state-publisher ros-lyrical-joint-state-publisher-gui \
  ros-lyrical-ros-gz ros-lyrical-gz-ros2-control \
  ros-lyrical-ros2-control ros-lyrical-ros2-controllers \
  ros-lyrical-moveit ros-lyrical-moveit-configs-utils \
  ros-lyrical-launch-testing ros-lyrical-launch-testing-ament-cmake ros-lyrical-cv-bridge

# Firmware for the Arduino Uno, and the Python libraries ROS nodes use
sudo apt-get install -y gcc-avr avr-libc python3-numpy python3-opencv python3-serial

echo "Done. ROS is in /opt/ros/lyrical"
