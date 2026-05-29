#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="/home/pi/indoory_ros"
START_SCRIPT="${ROOT_DIR}/scripts/start_pi_rosbridge_client.sh"
CLIENT_SCRIPT="${ROOT_DIR}/scripts/pi_rosbridge_client.py"
ENV_FILE="${XLEROBOT_IO_ENV:-${ROOT_DIR}/robot/xlerobot_robot_io.env}"
LOCK_FILE="${PI_ROSBRIDGE_CLIENT_LOCK:-/tmp/indoory_pi_rosbridge_client.lock}"

if [ -f "${ENV_FILE}" ]; then
  set -a
  # shellcheck disable=SC1090
  source "${ENV_FILE}"
  set +a
fi

if [ -z "${ROSBRIDGE_URL:-}" ]; then
  if [ -n "${COMPUTE_PC_HOST:-}" ]; then
    ROSBRIDGE_URL="ws://${COMPUTE_PC_HOST}:9090"
  else
    ROSBRIDGE_URL="ws://127.0.0.1:9090"
  fi
fi
export ROSBRIDGE_URL

client_pids() {
  pgrep -f "${CLIENT_SCRIPT}" || true
}

describe_pid() {
  local pid="$1"
  local cmdline=""

  if [ -r "/proc/${pid}/cmdline" ]; then
    cmdline="$(tr '\0' ' ' <"/proc/${pid}/cmdline")"
  fi

  echo "  pid ${pid}: ${cmdline:-unknown}" >&2
}

stop_existing_clients() {
  local pids=()

  mapfile -t pids < <(client_pids)
  if [ "${#pids[@]}" -eq 0 ]; then
    return 0
  fi

  echo "Stopping existing pi_rosbridge_client process(es)." >&2
  for pid in "${pids[@]}"; do
    describe_pid "${pid}"
    kill -TERM "${pid}" >/dev/null 2>&1 || true
  done

  sleep "${STOP_GRACE_S:-2}"

  mapfile -t pids < <(client_pids)
  if [ "${#pids[@]}" -eq 0 ]; then
    return 0
  fi

  if [ "${FORCE:-0}" = "1" ]; then
    echo "Force killing remaining pi_rosbridge_client process(es)." >&2
    for pid in "${pids[@]}"; do
      describe_pid "${pid}"
      kill -KILL "${pid}" >/dev/null 2>&1 || true
    done
    return 0
  fi

  echo "Existing pi_rosbridge_client process(es) did not stop. Set FORCE=1 to kill them." >&2
  for pid in "${pids[@]}"; do
    describe_pid "${pid}"
  done
  exit 1
}

exec 9>"${LOCK_FILE}"
if ! flock -n 9; then
  echo "pi_rosbridge_client start is already locked by another running instance." >&2
  exit 0
fi

mapfile -t existing_pids < <(client_pids)
if [ "${#existing_pids[@]}" -gt 0 ]; then
  if [ "${RESTART_ROSBRIDGE_CLIENT:-0}" = "1" ]; then
    stop_existing_clients
  else
    echo "pi_rosbridge_client is already running; not starting a duplicate." >&2
    echo "Target ROSBRIDGE_URL would be: ${ROSBRIDGE_URL}" >&2
    for pid in "${existing_pids[@]}"; do
      describe_pid "${pid}"
    done
    echo "Set RESTART_ROSBRIDGE_CLIENT=1 to replace the existing client." >&2
    exit 0
  fi
fi

echo "Starting pi_rosbridge_client with ROSBRIDGE_URL=${ROSBRIDGE_URL}" >&2
exec "${START_SCRIPT}"
