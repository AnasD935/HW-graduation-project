#!/bin/bash
set -eo pipefail
source /opt/ros/lyrical/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=0.0.0.0 port:=9090 &
ros=$!
python3 -u bridge.py /dev/mega &
bridge=$!
trap 'kill "$bridge" "$ros" 2>/dev/null || true' EXIT
wait -n
