#!/usr/bin/env bash
set -e

source /home/pi/.miniforge3/etc/profile.d/conda.sh
conda activate lerobot

ENV_FILE="${XLEROBOT_IO_ENV:-/home/pi/indoory_ros/robot/xlerobot_robot_io.env}"
if [ -f "${ENV_FILE}" ]; then
  set -a
  # shellcheck disable=SC1090
  source "${ENV_FILE}"
  set +a
fi

ROBOT_PORT="${ROBOT_PORT:-/dev/ttyACM0}"
CMD_PORT="${CMD_PORT:-5555}"
OBS_PORT="${OBS_PORT:-5556}"
RUN_SECONDS="${RUN_SECONDS:-86400}"
MAX_LOOP_HZ="${MAX_LOOP_HZ:-200}"
BASE_OBS_RATE_HZ="${BASE_OBS_RATE_HZ:-0}"
MAX_RAW="${MAX_RAW:-3000}"

python /home/pi/indoory_ros/scripts/xlerobot_base_host.py \
  --port "${ROBOT_PORT}" \
  --cmd-port "${CMD_PORT}" \
  --obs-port "${OBS_PORT}" \
  --run-seconds "${RUN_SECONDS}" \
  --loop-hz "${MAX_LOOP_HZ}" \
  --obs-rate-hz "${BASE_OBS_RATE_HZ}" \
  --max-raw "${MAX_RAW}"
