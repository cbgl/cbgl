#!/bin/bash
# Run the unit and launch tests of fsm_localisation and cbgl_global_localisation.
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source /opt/cbgl_ws/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-58}"
cd /opt/cbgl_ws
status=0
colcon test --parallel-workers 1 --packages-select fsm_localisation cbgl_global_localisation \
  --ctest-args -j1 --output-on-failure || status=$?
colcon test-result --verbose || status=$?
if [ "${status}" -eq 0 ]; then
  echo "[tests] RESULT: PASS"
else
  echo "[tests] RESULT: FAIL"
fi
exit "${status}"
