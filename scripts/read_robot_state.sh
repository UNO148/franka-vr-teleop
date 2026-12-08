#!/usr/bin/env bash
# Read-only. Does not call Robot::control, recovery, homing or move.
#   bash scripts/read_robot_state.sh IP                 one state snapshot
#   bash scripts/read_robot_state.sh IP --latency 30    passive 1 kHz stream quality test
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
cmake -S tools/robot_probe -B build/robot_probe -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build build/robot_probe -j2 >/dev/null
ip="${1:?Specify the robot C2 IP address}"
shift || true
if [ "${1:-}" = "--latency" ]; then
  secs="${2:-30}"
  exec timeout "$(( ${secs%.*} + 15 ))" build/robot_probe/franka_read_state "$ip" --latency "$secs"
fi
timeout 12 build/robot_probe/franka_read_state "$ip"
