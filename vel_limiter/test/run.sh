#!/usr/bin/env bash
# Starts the Rattle velocity limiter and runs check.py against it: a stock rclpy node that sends commands on
# cmd_vel_raw and checks every Twist the limiter publishes on cmd_vel. Exits 0 only if every check passes.
#
# Usage: vel_limiter/test/run.sh OUTPUT_FOLDER
# Build the node first: bazel build //vel_limiter:vel_limiter
# The run uses its own ROS domain (ROS_DOMAIN_ID, 61 unless set) and is limited to this machine.
set -u
here=$(cd "$(dirname "$0")" && pwd)
ros=$here/../..
out=${1:?output folder}
mkdir -p "$out"
set +u
source "${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-61} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout 40 "$ros/bazel-bin/vel_limiter/vel_limiter" > "$out/node.log" 2>&1 &
node=$!
sleep 1
timeout 35 python3 "$here/check.py" "$out/result.json" | tee "$out/check.log"
status=${PIPESTATUS[0]}
kill "$node" 2>/dev/null
wait "$node" 2>/dev/null
echo "--- the limiter's own output (last 12 lines)"
tail -12 "$out/node.log"
exit "$status"
