#!/usr/bin/env bash
# Direct libfranka: no ROS nodes. move/grasp arguments actuate the real hand.
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
exec build/robot_probe/franka_gripper_direct "$@"
