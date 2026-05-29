#!/usr/bin/env bash
set -e

/home/pi/.miniforge3/envs/lerobot/bin/python \
  /home/pi/indoory_ros/scripts/watch_xlerobot_observations.py "$@"
