#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
docker build -t virabot-pty:local ros
docker run --rm --network none --tmpfs /data --tmpfs /approval --tmpfs /runtime \
  -e VIRABOT_PTY_LAB=1 -e ROS_DOMAIN_ID=84 virabot-pty:local \
  bash -c 'source /opt/ros/lyrical/setup.bash && python3 serial_lab.py'
