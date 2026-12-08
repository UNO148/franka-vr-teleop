#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
cmake -S tools/direct_control -B build/direct_control -DCMAKE_BUILD_TYPE=Release
cmake --build build/direct_control -j4
