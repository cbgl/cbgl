#!/bin/bash
# Run CBGL at the paper's own 16 poses (see paper_poses_demo.py for options).
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source /opt/cbgl_ws/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-58}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="/opt/cbgl_demo:${PYTHONPATH}"
exec python3 -P /opt/cbgl_demo/paper_poses_demo.py
