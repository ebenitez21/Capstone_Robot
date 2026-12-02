#!/usr/bin/env bash
set -e

echo "=== East Texas A&M EB-65 Raspberry Pi Setup ==="
sudo apt-get update
sudo apt-get install -y \
  python3-serial \
  python3-colcon-common-extensions \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-foxglove-bridge \
  ros-jazzy-joint-state-publisher

# Grant USB serial permissions for STM32 Nucleo (/dev/ttyACM0)
sudo usermod -aG dialout "$USER"

chmod +x stm32_bridge.py web_sliders.py pi_setup.sh

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

echo ""
echo "Setup complete! Log out and back in once (for USB dialout permissions), then run:"
echo "  cd ~/Capstone_Robot && source install/setup.bash && ros2 launch arm_description real_robot.launch.py"
