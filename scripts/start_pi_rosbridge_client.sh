#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="/home/pi/indoory_ros"
ENV_FILE="${XLEROBOT_IO_ENV:-${ROOT_DIR}/robot/xlerobot_robot_io.env}"

source /home/pi/.miniforge3/etc/profile.d/conda.sh
conda activate lerobot

if [ -d /home/pi/librealsense/build/Release ]; then
  export PYTHONPATH="/home/pi/librealsense/build/Release:${PYTHONPATH:-}"
fi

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

ARGS=(
  --rosbridge-url "${ROSBRIDGE_URL}"
  --loop-hz "${LOOP_HZ:-200}"
  --command-host "${COMMAND_HOST:-127.0.0.1}"
  --command-port "${CMD_PORT:-5555}"
  --observation-host "${OBSERVATION_HOST:-127.0.0.1}"
  --observation-port "${OBS_PORT:-5556}"
  --cmd-vel-topic "${CMD_VEL_TOPIC:-/xlerobot/cmd_vel}"
  --odom-topic "${ODOM_TOPIC:-/xlerobot/odom}"
  --odom-frame-id "${ODOM_FRAME_ID:-odom}"
  --base-frame-id "${BASE_FRAME_ID:-base_link}"
  --tf-static-topic "${TF_STATIC_TOPIC:-/tf_static}"
  --static-tf-rate-s "${STATIC_TF_RATE_S:-5}"
  --command-rate-hz "${COMMAND_RATE_HZ:-200}"
  --command-timeout-s "${COMMAND_TIMEOUT_S:-0.5}"
  --max-linear-x "${MAX_LINEAR_X:-0.30}"
  --max-linear-y "${MAX_LINEAR_Y:-0.30}"
  --max-angular-z "${MAX_ANGULAR_Z:-1.57}"
  --observation-image-keys "${OBSERVATION_IMAGE_KEYS:-front,wrist}"
  --observation-image-topic-prefix "${OBSERVATION_IMAGE_TOPIC_PREFIX:-/xlerobot/camera}"
  --log-level "${LOG_LEVEL:-INFO}"
)

if [ "${PUBLISH_TF:-1}" = "0" ]; then
  ARGS+=(--no-publish-tf)
fi

if [ "${ENABLE_CAMERA:-0}" = "1" ]; then
  ARGS+=(
    --enable-camera
    --camera-device "${CAMERA_DEVICE:-/dev/video0}"
    --camera-topic "${CAMERA_TOPIC:-/xlerobot/camera/front/image/compressed}"
    --camera-frame-id "${CAMERA_FRAME_ID:-front_camera}"
    --camera-rate-hz "${CAMERA_RATE_HZ:-20}"
    --camera-width "${CAMERA_WIDTH:-640}"
    --camera-height "${CAMERA_HEIGHT:-480}"
    --camera-jpeg-quality "${CAMERA_JPEG_QUALITY:-80}"
  )
fi

if [ "${ENABLE_REALSENSE:-0}" = "1" ]; then
  ARGS+=(
    --enable-realsense
    --realsense-color-topic "${REALSENSE_COLOR_TOPIC:-/xlerobot/camera/front/image/compressed}"
    --realsense-depth-topic "${REALSENSE_DEPTH_TOPIC:-/xlerobot/camera/depth/image/compressed}"
    --realsense-imu-topic "${REALSENSE_IMU_TOPIC:-/xlerobot/imu/data}"
    --realsense-color-frame-id "${REALSENSE_COLOR_FRAME_ID:-camera_color_optical_frame}"
    --realsense-depth-frame-id "${REALSENSE_DEPTH_FRAME_ID:-camera_depth_optical_frame}"
    --realsense-imu-frame-id "${REALSENSE_IMU_FRAME_ID:-camera_imu_optical_frame}"
    --realsense-width "${REALSENSE_WIDTH:-640}"
    --realsense-height "${REALSENSE_HEIGHT:-480}"
    --realsense-stream-fps "${REALSENSE_STREAM_FPS:-30}"
    --realsense-color-rate-hz "${REALSENSE_COLOR_RATE_HZ:-15}"
    --realsense-depth-rate-hz "${REALSENSE_DEPTH_RATE_HZ:-15}"
    --realsense-imu-rate-hz "${REALSENSE_IMU_RATE_HZ:-100}"
    --realsense-jpeg-quality "${REALSENSE_JPEG_QUALITY:-80}"
  )
  if [ "${REALSENSE_ENABLE_DEPTH:-1}" = "0" ]; then
    ARGS+=(--no-realsense-enable-depth)
  fi
  if [ "${REALSENSE_ENABLE_IMU:-1}" = "0" ]; then
    ARGS+=(--no-realsense-enable-imu)
  fi
  if [ "${REALSENSE_ALIGN_DEPTH_TO_COLOR:-1}" = "0" ]; then
    ARGS+=(--no-realsense-align-depth-to-color)
  fi
fi

if [ "${ENABLE_LIDAR:-0}" = "1" ]; then
  ARGS+=(
    --enable-lidar
    --lidar-port "${RPLIDAR_PORT:-/dev/ttyUSB0}"
    --lidar-baudrate "${RPLIDAR_BAUDRATE:-460800}"
    --lidar-angle-offset-deg "${LIDAR_ANGLE_OFFSET_DEG:-0.0}"
    --lidar-frame-id "${LIDAR_FRAME_ID:-laser}"
    --lidar-x "${LIDAR_X:-0.0}"
    --lidar-y "${LIDAR_Y:-0.0}"
    --lidar-z "${LIDAR_Z:-0.0}"
    --lidar-roll "${LIDAR_ROLL:-0.0}"
    --lidar-pitch "${LIDAR_PITCH:-0.0}"
    --lidar-yaw "${LIDAR_YAW:-0.0}"
    --scan-topic "${SCAN_TOPIC:-/xlerobot/scan}"
    --scan-rate-hz "${SCAN_RATE_HZ:-10}"
    --scan-bins "${SCAN_BINS:-360}"
    --lidar-range-min "${LIDAR_RANGE_MIN:-0.15}"
    --lidar-range-max "${LIDAR_RANGE_MAX:-12.0}"
  )
fi

python "${ROOT_DIR}/scripts/pi_rosbridge_client.py" "${ARGS[@]}"
