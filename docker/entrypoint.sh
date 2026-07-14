#!/usr/bin/env bash
set -e

# Source ROS2 Jazzy so rclpy / ur_msgs / control_msgs are importable.
source /opt/ros/jazzy/setup.bash

# If a local overlay workspace was mounted and built, source it too.
if [ -f /workspace/install/setup.bash ]; then
    source /workspace/install/setup.bash
fi

exec "$@"
