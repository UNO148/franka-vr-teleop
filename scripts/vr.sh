#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
case "${1:-help}" in
  capture)
    shift
    exec .venv-capture/bin/python -m franka_quest.capture "$@"
    ;;
  capture-real)
    shift
    exec .venv-capture/bin/python -m franka_quest.capture --port 5557 "$@"
    ;;
  direct|direct-fake)
    mode="$1"
    shift
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    if [ "$mode" = direct-fake ]; then
      exec /usr/bin/python3 scripts/teleop.py --simulate "$@"
    else
      exec /usr/bin/python3 scripts/teleop.py "$@"
    fi
    ;;
  fake|real)
    mode="$1"
    shift
    if [ "$mode" = real ]; then
      export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-178}"
    else
      export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-177}"
    fi
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    if [ "$mode" = real ]; then
      exec ros2 launch "$PWD/launch/quest_servo.launch.py" use_fake_hardware:=false input_port:=5557 "$@"
    else
      exec ros2 launch "$PWD/launch/quest_servo.launch.py" use_fake_hardware:=true "$@"
    fi
    ;;
  *)
    echo 'Direct: bash scripts/vr.sh direct --enable-robot [--stage 1|2|3] [--no-gripper]; direct-fake for offline plant'
    echo 'Usage: bash scripts/vr.sh capture | fake [mock_input:=true] | capture-real | real enable_robot:=true robot_ip:=<C2-IP> [realtime:=auto|off]'
    ;;
esac
