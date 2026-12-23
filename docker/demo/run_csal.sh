#!/bin/bash
# CSAL experiment on the real scans: fetch and check the data, run, evaluate.
# With "prepare" as argument only the data are prepared (for the ROS 1 image).
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source /opt/cbgl_ws/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-58}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="/opt/cbgl_demo:/opt/cbgl_demo/python:${PYTHONPATH}"
OUTPUT_DIR="${OUTPUT_DIR:-$(mktemp -d)}"
export OUTPUT_DIR
export DATA_DIR="${DATA_DIR:-${OUTPUT_DIR}}"
if [ ! -f "${DATA_DIR}/csal_pairs.npz" ]; then
  python3 -P /opt/cbgl_demo/csal_data.py
fi
if [ "${1:-}" = "prepare" ]; then
  exit 0
fi
python3 -P /opt/cbgl_demo/csal_demo.py
python3 -P /opt/cbgl_demo/csal_eval.py "${OUTPUT_DIR}/answers_ros2.csv"
