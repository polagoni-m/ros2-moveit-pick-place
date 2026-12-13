#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
cd /ws
case "$1" in
  unit)
    colcon test --ctest-args -LE integration --event-handlers console_cohesion+
    colcon test-result --verbose ;;
  integration)
    colcon test --packages-select pnp_task --ctest-args -L integration --event-handlers console_cohesion+
    colcon test-result --verbose ;;
  *) exec "$@" ;;
esac
