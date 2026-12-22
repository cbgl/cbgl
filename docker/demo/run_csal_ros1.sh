#!/bin/bash
# CSAL experiment with the ROS 1 code: WORKERS nodes side by side, each with a
# ROS master of its own. Writes answers_ros1.csv in OUTPUT_DIR.
set -eo pipefail
source /opt/ros/kinetic/setup.bash
source /opt/cbgl_ws/devel_isolated/setup.bash
: "${OUTPUT_DIR:?set OUTPUT_DIR to the folder that holds csal_pairs.npz}"
export WORKERS="${WORKERS:-3}"
export ROS_IP=127.0.0.1
pids=()
for ((worker = 0; worker < WORKERS; worker++)); do
  (
    export WORKER="${worker}"
    export ROS_MASTER_URI="http://127.0.0.1:$((11411 + worker))"
    export ROS_HOME="/tmp/ros_${worker}"
    roscore -p "$((11411 + worker))" > /dev/null 2>&1 &
    core=$!
    until rosparam list > /dev/null 2>&1; do sleep 0.5; done
    status=0
    python /opt/cbgl_demo/csal_ros1.py || status=$?
    kill "${core}"
    exit "${status}"
  ) &
  pids+=("$!")
done
status=0
for pid in "${pids[@]}"; do wait "${pid}" || status=$?; done
head -n 1 "${OUTPUT_DIR}/answers_ros1_0.csv" > "${OUTPUT_DIR}/answers_ros1.csv"
for ((worker = 0; worker < WORKERS; worker++)); do
  tail -n +2 "${OUTPUT_DIR}/answers_ros1_${worker}.csv"
done | sort -t, -n -k1,1 >> "${OUTPUT_DIR}/answers_ros1.csv"
echo "[csal] wrote ${OUTPUT_DIR}/answers_ros1.csv, status ${status}"
exit "${status}"
