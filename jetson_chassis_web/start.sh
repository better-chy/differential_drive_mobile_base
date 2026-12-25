#!/bin/bash
# Portable launcher based on the Jetson configuration.
set -e
cd "$(dirname "$0")"
source "$HOME/chassis_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=67
case "$1" in
  driver) exec "$HOME/chassis_ws/install/chassis_driver/lib/chassis_driver/chassis_node" --ros-args --params-file "$HOME/chassis_ws/install/chassis_driver/share/chassis_driver/config/chassis.yaml" ;;
  web) exec /usr/bin/python3 -u bridge.py ;;
  *) echo "Usage: bash start.sh driver|web" >&2; exit 2 ;;
esac
