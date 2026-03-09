#!/bin/bash
# Standalone build - no ROS2, no colcon
set -e
cd "$(dirname "$0")"
mkdir -p build
cd build
cmake ..
make -j$(nproc)
echo "Build done. Run: ./example_remote_control"
