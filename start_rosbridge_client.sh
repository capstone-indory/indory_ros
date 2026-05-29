#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="/home/pi/indoory_ros"

# Default to an explicit host/port contract instead of a stale fixed IP.
: "${ROSBRIDGE_HOST:=${COMPUTE_PC_HOST:-127.0.0.1}}"
: "${ROSBRIDGE_PORT:=9090}"
: "${ROSBRIDGE_URL:=ws://${ROSBRIDGE_HOST}:${ROSBRIDGE_PORT}}"
export ROSBRIDGE_URL
export ROSBRIDGE_HOST ROSBRIDGE_PORT

exec "${ROOT_DIR}/scripts/start_pi_rosbridge_client_once.sh"
