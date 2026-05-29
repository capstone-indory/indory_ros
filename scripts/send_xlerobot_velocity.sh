#!/usr/bin/env bash
set -e

/home/pi/.miniforge3/envs/lerobot/bin/python \
  /home/pi/indoory_ros/scripts/send_xlerobot_velocity.py "$@"
