#!/usr/bin/env bash
set -e

source /home/pi/.miniforge3/etc/profile.d/conda.sh
conda activate lerobot

cd /home/pi/lerobot

if [ -z "${ROBOT_ID:-}" ]; then
  if [ -f /home/pi/.cache/huggingface/lerobot/calibration/robots/lekiwi/indoory_xlerobot.json ]; then
    ROBOT_ID="indoory_xlerobot"
  elif [ -f /home/pi/.cache/huggingface/lerobot/calibration/robots/lekiwi/my_awesome_kiwi.json ]; then
    ROBOT_ID="my_awesome_kiwi"
  elif [ -f /home/pi/.cache/huggingface/lerobot/calibration/robots/lekiwi/my_lekiwi.json ]; then
    ROBOT_ID="my_lekiwi"
  else
    ROBOT_ID="indoory_xlerobot"
  fi
fi
ROBOT_PORT="${ROBOT_PORT:-/dev/ttyACM0}"
CMD_PORT="${CMD_PORT:-5555}"
OBS_PORT="${OBS_PORT:-5556}"
RUN_SECONDS="${RUN_SECONDS:-86400}"
MAX_LOOP_HZ="${MAX_LOOP_HZ:-20}"

python -m lerobot.robots.lekiwi.lekiwi_host \
  --robot.id="${ROBOT_ID}" \
  --robot.port="${ROBOT_PORT}" \
  --host.port_zmq_cmd="${CMD_PORT}" \
  --host.port_zmq_observations="${OBS_PORT}" \
  --host.connection_time_s="${RUN_SECONDS}" \
  --host.max_loop_freq_hz="${MAX_LOOP_HZ}"
