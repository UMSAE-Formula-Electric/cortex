#!/bin/bash

source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash

colcon test "$@" --merge-install --event-handlers console_cohesion+
