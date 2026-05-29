#!/usr/bin/env bash
set -euo pipefail

echo "Pi bringup now uses the thin rosbridge client." >&2
echo "Set COMPUTE_PC_HOST or ROSBRIDGE_URL, then run:" >&2
echo "  /home/pi/indoory_ros/scripts/start_pi_bridge_stack.sh" >&2
echo >&2
echo "Example:" >&2
echo "  COMPUTE_PC_HOST=192.168.0.10 /home/pi/indoory_ros/scripts/start_pi_bridge_stack.sh" >&2
exit 1
