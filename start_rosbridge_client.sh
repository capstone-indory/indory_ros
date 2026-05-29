#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="/home/pi/indoory_ros"

# Default rosbridge target found on the current Tailscale network.
: "${ROSBRIDGE_URL:=ws://100.73.67.97:9090}"
export ROSBRIDGE_URL

exec "${ROOT_DIR}/scripts/start_pi_rosbridge_client_once.sh"
