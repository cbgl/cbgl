#!/bin/bash
# Run the headless CBGL Willow Garage demo (see willow_demo.py for options).
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source /opt/cbgl_ws/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-58}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec python3 -P /opt/cbgl_demo/willow_demo.py
