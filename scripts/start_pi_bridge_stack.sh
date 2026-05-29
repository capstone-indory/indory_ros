#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="/home/pi/indoory_ros"
ENV_FILE="${XLEROBOT_IO_ENV:-${ROOT_DIR}/robot/xlerobot_robot_io.env}"
HOST_PID=""
ISAAC_COMPAT_PID=""

if [ -f "${ENV_FILE}" ]; then
  set -a
  # shellcheck disable=SC1090
  source "${ENV_FILE}"
  set +a
fi

CMD_PORT="${CMD_PORT:-5555}"
OBS_PORT="${OBS_PORT:-5556}"
ALLOW_SENSOR_ONLY_ON_BASE_FAIL="${ALLOW_SENSOR_ONLY_ON_BASE_FAIL:-0}"

port_in_use() {
  local port="$1"
  ss -ltn | awk -v port=":${port}" '$4 ~ port "$" { found = 1 } END { exit !found }'
}

show_port_owner() {
  local port="$1"
  ss -ltnp | awk -v port=":${port}" '$4 ~ port "$" { print }'
}

cleanup() {
  set +e
  "${ROOT_DIR}/scripts/safe_stop_xlerobot.sh" >/dev/null 2>&1
  if [ -n "${HOST_PID}" ] && kill -0 "${HOST_PID}" >/dev/null 2>&1; then
    kill "${HOST_PID}" >/dev/null 2>&1
    wait "${HOST_PID}" >/dev/null 2>&1
  fi
  if [ -n "${ISAAC_COMPAT_PID}" ] && kill -0 "${ISAAC_COMPAT_PID}" >/dev/null 2>&1; then
    kill "${ISAAC_COMPAT_PID}" >/dev/null 2>&1
    wait "${ISAAC_COMPAT_PID}" >/dev/null 2>&1
  fi
}

trap cleanup EXIT INT TERM

if [ "${START_BASE_HOST:-1}" = "1" ]; then
  if port_in_use "${CMD_PORT}" || port_in_use "${OBS_PORT}"; then
    if [ "${BASE_REUSE_EXISTING:-1}" = "1" ]; then
      echo "Reusing existing base host on ZMQ ports ${CMD_PORT}/${OBS_PORT}." >&2
      show_port_owner "${CMD_PORT}" >&2 || true
      show_port_owner "${OBS_PORT}" >&2 || true
    else
      echo "Base ZMQ ports ${CMD_PORT}/${OBS_PORT} are already in use." >&2
      show_port_owner "${CMD_PORT}" >&2 || true
      show_port_owner "${OBS_PORT}" >&2 || true
      exit 1
    fi
  else
    "${ROOT_DIR}/scripts/start_xlerobot_host.sh" &
    HOST_PID="$!"
    sleep "${BASE_STARTUP_S:-3}"
    if ! kill -0 "${HOST_PID}" >/dev/null 2>&1; then
      host_status=0
      wait "${HOST_PID}" || host_status="$?"
      HOST_PID=""
      if [ "${ALLOW_SENSOR_ONLY_ON_BASE_FAIL}" = "1" ]; then
        echo "Base host exited with status ${host_status}; continuing sensor-only." >&2
      else
        exit "${host_status}"
      fi
    fi
    if ! port_in_use "${CMD_PORT}" || ! port_in_use "${OBS_PORT}"; then
      if [ "${ALLOW_SENSOR_ONLY_ON_BASE_FAIL}" = "1" ]; then
        echo "Base host did not open ZMQ ports ${CMD_PORT}/${OBS_PORT}; continuing sensor-only." >&2
      else
        echo "Base host did not open ZMQ ports ${CMD_PORT}/${OBS_PORT}." >&2
        exit 1
      fi
    fi
  fi
fi

case "${START_ISAAC_COMPAT_GATEWAY:-0}" in
  1|true|yes|on)
    "${ROOT_DIR}/scripts/start_pi_isaac_compat_gateway.sh" &
    ISAAC_COMPAT_PID="$!"
    sleep "${ISAAC_COMPAT_STARTUP_S:-1}"
    if ! kill -0 "${ISAAC_COMPAT_PID}" >/dev/null 2>&1; then
      wait "${ISAAC_COMPAT_PID}"
    fi
    ;;
esac

"${ROOT_DIR}/scripts/start_pi_rosbridge_client_once.sh"
