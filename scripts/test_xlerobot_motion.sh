#!/usr/bin/env bash
set -e

echo "Sending a tiny forward command for 0.4s, then stop."
/home/pi/indoory_ros/scripts/send_xlerobot_velocity.sh --x 0.04 --y 0 --theta 0 --duration 0.4
sleep 0.2
/home/pi/indoory_ros/scripts/safe_stop_xlerobot.sh
