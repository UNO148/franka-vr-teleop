#!/usr/bin/env bash
# Read-only preflight; no robot connection or service start.
cd "$(dirname "$0")/.." || exit 1
echo '--- GPU ---'
nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
echo '--- Capture ---'
.venv-capture/bin/python -c 'from importlib.metadata import version; from isaaccapture.deviceio import ControllerTracker; print("isaaccapture", version("isaaccapture")); print("ControllerTracker OK")'
echo '--- ROS ---'
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 pkg prefix franka_hardware
ros2 pkg prefix moveit_servo
echo '--- Real-time kernel (required for real hardware only) ---'
uname -r
if [ -f /sys/kernel/realtime ]; then cat /sys/kernel/realtime; else echo 'NOT READY: PREEMPT_RT kernel is not active'; fi
echo "Realtime priority limit: $(ulimit -r)"
echo '--- CloudXR status (does not start/stop service) ---'
.venv-capture/bin/python -m isaaccapture.cloudxr.service status
