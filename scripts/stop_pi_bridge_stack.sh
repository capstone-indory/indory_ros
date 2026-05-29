#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="/home/pi/indoory_ros"

"${ROOT_DIR}/scripts/safe_stop_xlerobot.sh" >/dev/null 2>&1 || true

patterns=(
  "${ROOT_DIR}/scripts/pi_rosbridge_client.py"
  "${ROOT_DIR}/scripts/pi_isaac_compat_gateway.py"
  "${ROOT_DIR}/scripts/start_pi_isaac_compat_gateway.sh"
  "${ROOT_DIR}/scripts/start_pi_rosbridge_client_once.sh"
  "${ROOT_DIR}/scripts/xlerobot_base_host.py"
  "${ROOT_DIR}/scripts/start_pi_rosbridge_client.sh"
  "${ROOT_DIR}/scripts/start_xlerobot_host.sh"
  "${ROOT_DIR}/scripts/start_pi_bridge_stack.sh"
)

for pattern in "${patterns[@]}"; do
  pkill -TERM -f "${pattern}" >/dev/null 2>&1 || true
done

sleep "${STOP_GRACE_S:-2}"

if [ "${FORCE:-0}" = "1" ]; then
  for pattern in "${patterns[@]}"; do
    pkill -KILL -f "${pattern}" >/dev/null 2>&1 || true
  done
fi
