#!/bin/bash

source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash

# -DBUILD_NODE_EXECUTABLES=1

colcon build "$@" --merge-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
