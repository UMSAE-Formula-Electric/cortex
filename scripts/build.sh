#!/bin/bash

source /opt/ros/humble/setup.bash
# Not there yet on the first build of a fresh workspace.
if [ -f /workspace/install/setup.bash ]; then
  source /workspace/install/setup.bash
fi

# Extra CMake options go in CORTEX_CMAKE_ARGS (colcon keeps only one --cmake-args list, so they
# cannot be passed as arguments to this script). For example, to also build one standalone
# executable per node:
#   CORTEX_CMAKE_ARGS="-DBUILD_NODE_EXECUTABLES=ON" scripts/build.sh

# shellcheck disable=SC2086
colcon build "$@" --merge-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON $CORTEX_CMAKE_ARGS
