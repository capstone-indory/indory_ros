# indoory_ros

`indoory_ros`는 Raspberry Pi 5에 붙은 xLeRobot/LeKiwi 하드웨어를 Compute PC의 ROS 2 그래프에 연결하는 워크스페이스입니다.

현재 구조는 Pi를 가볍게 두고, ROS 2 / Nav2 / SLAM / Foxglove / `rosbridge_server`는 Compute PC에서 실행하는 방식입니다.

```text
[Compute PC]
ROS 2 / Nav2 / SLAM / Foxglove / rosbridge_server
        ^
        | WebSocket TCP :9090
        v
[Raspberry Pi 5]
lerobot Python env + thin rosbridge client
Feetech base / RPLIDAR / optional camera
```

## 역할 분리

Compute PC:

- ROS 2 전체 그래프 실행
- Nav2, SLAM, RViz/Foxglove, `rosbridge_server`
- `/xlerobot/cmd_vel` publish
- `/xlerobot/odom`, `/xlerobot/scan`, `/xlerobot/camera/*`, `/tf` subscribe

Raspberry Pi 5:

- `/home/pi/.miniforge3/envs/lerobot` 환경 사용
- Feetech base host 실행
- Compute PC의 `ws://<compute-pc-ip>:9090`에 WebSocket 연결
- rosbridge JSON 프로토콜로 ROS topic 중계

Pi에는 ROS 2가 없어도 됩니다.

## 주요 파일

- `scripts/start_pi_bridge_stack.sh`: Pi 권장 실행 스크립트. base host와 rosbridge client를 함께 실행합니다.
- `scripts/start_pi_rosbridge_client_once.sh`: base host가 이미 떠 있을 때 client만 실행합니다. 기존 client가 있으면 중복 실행하지 않습니다.
- `scripts/start_pi_rosbridge_client.sh`: 내부 실행용 client 스크립트. 직접 반복 실행하면 client가 중복될 수 있습니다.
- `scripts/stop_pi_bridge_stack.sh`: Pi bridge/base 프로세스 정리와 safe stop.
- `scripts/pi_rosbridge_client.py`: 표준 라이브러리 기반 rosbridge WebSocket client.
- `robot/xlerobot_robot_io.env`: Pi I/O bridge 토픽, 라이다, 방향 보정 기본값.
- `scripts/start_xlerobot_host.sh`: Feetech base-only host 실행.
- `scripts/xlerobot_base_host.py`: 바퀴 모터 `7`, `8`, `9` 전용 ZMQ host.
- `scripts/safe_stop_xlerobot.sh`: base 정지 명령 송신.
- `scripts/watch_xlerobot_observations.sh`: 로컬 ZMQ 관측 확인.
- `src/indoory_xlerobot_bridge`: ROS 2가 있는 환경에서 쓸 수 있는 legacy ZMQ bridge 패키지.
- `isaac_sim_zmq_bridge`: `indory_isaac_sim` 서버의 ZMQ client contract(`5555/5556/5557`)를 ROS 2 토픽으로 연결하는 추가 노드.

## 현재 확인된 Pi 상태

- ROS 2: 설치되어 있지 않음
- LeRobot 환경: `/home/pi/.miniforge3/envs/lerobot`
- base 포트: `/dev/ttyACM0`
- RPLIDAR 후보 포트: `/dev/ttyUSB0`
- camera 후보: `/dev/video0` 등
- 감지된 바퀴 모터: `7`, `8`, `9`
- `pyzmq`, `cv2`, `serial`: 사용 가능
- Python `rplidar` 패키지: `rplidar-roboticia` 설치됨
- RPLIDAR 기본값: `/dev/ttyUSB0`, `460800` baud, `LIDAR_ANGLE_OFFSET_DEG=180.0`
- USB camera 기본값: `/dev/video0` -> `/xlerobot/camera/front/image/compressed`, JPEG quality `80`, `20 Hz`

## Compute PC 실행

Compute PC에서 ROS 2와 rosbridge를 실행합니다.

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090
```

Nav2/SLAM/Foxglove도 Compute PC에서 실행합니다. Foxglove는 Compute PC의 ROS 그래프 또는 rosbridge에 연결하면 됩니다.

## Isaac Sim 서버/client 노드

`capstone-indory/indory_isaac_sim` 서버는 Isaac Sim을 계속 켜 둔 채 client가 ZMQ로 붙는 구조입니다. 새 ROS 2 노드는 그 client contract를 그대로 씁니다.

```text
[Isaac Sim server]
PUB :5555 sensor streams -> ROS 2 node subscribes
PULL :5556 commands      <- ROS 2 node pushes xlerobot_v1/v1.1 commands
REP :5557 RPC           <-> ROS 2 node checks fleet_info/health
```

이 노드는 ROS 2가 있는 Pi 이미지나 Compute PC에서 실행합니다. 기존 `rosbridge` 방식 Pi 런타임은 그대로 유지됩니다.

ROS 2 환경에서 실행:

```bash
cd /home/pi/indoory_ros
colcon build --symlink-install
source install/setup.bash
ros2 launch indoory_xlerobot_bridge isaac_bridge.launch.py sim_host:=<isaac-host-ip> robot_id:=0
```

기본 토픽:

- subscribe: `/xlerobot/cmd_vel`, `/xlerobot/teleop/joint_targets`
- publish: `/xlerobot/odom`, `/xlerobot/joint_states`, `/xlerobot/scan`, `/xlerobot/scan_mid`
- publish camera streams: `/xlerobot/camera/front/image/compressed`, `/xlerobot/camera/wrist/image/compressed`, `/xlerobot/camera/wrist_left/image/compressed`
- publish status: `/xlerobot/isaac/status`

`command_schema:=auto`가 기본값이라 시작 시 RPC `fleet_info`로 `xlerobot_v1`/`xlerobot_v1.1`을 맞춥니다. Isaac 서버가 VR mode로 떠 있으면 v1.1 metadata(`source_id`, `source_role`, `priority`, `lease_ms`)를 함께 보냅니다.

### Pi hardware -> indory_isaac_sim client compatibility

라즈베리파이에서 ROS 2 없이 실제 하드웨어 스캔을 `indory_isaac_sim`
클라이언트/WebXR 쪽으로 내보내려면 compatibility gateway를 같이 켭니다.
기존 rosbridge I/O는 그대로 유지되고, gateway가 rosbridge의
`/xlerobot/scan`과 `/xlerobot/odom`을 구독해 ZMQ `scan.<robot_id>` /
`proprio.<robot_id>`로 변환합니다. 반대로 ZMQ `base_cmd_vel` 명령은
rosbridge의 `/xlerobot/cmd_vel`로 다시 발행합니다.

```bash
START_ISAAC_COMPAT_GATEWAY=1 /home/pi/indoory_ros/scripts/start_pi_bridge_stack.sh
```

기본 포트는 `indory_isaac_sim`의 `homeserver_udp` 프로필과 맞춘
`8855/8856/8857`입니다. Pi base host의 로컬 ZMQ `5555/5556`과 충돌하지
않게 의도적으로 분리했습니다.
기본 bind host는 안전을 위해 `127.0.0.1`입니다. 다른 장비에서 직접
붙어야 할 때만 `ISAAC_COMPAT_BIND_HOST=0.0.0.0`을 명시하고, Tailscale
또는 방화벽으로 접근 범위를 제한하세요. Canonical `arm_joint_pos_target`
은 rad/m 단위라 hardware raw tick topic으로 전달하지 않습니다. 정말 raw
Feetech tick 명령을 보낼 때만 `ISAAC_COMPAT_ALLOW_RAW_JOINT_TARGETS=true`
와 `arm_joint_pos_target_units=feetech_ticks`를 같이 사용합니다.

```text
PUB  :8855  scan.0/proprio.0 -> indory_isaac_sim clients
PULL :8856  base_cmd_vel     <- keyboard/VR/WebXR command bridge
REP  :8857  fleet_info/topic_list/health
```

## Pi 실행

이 Pi에서는 워크스페이스 경로에서 아래 스크립트 하나만 실행하면 됩니다. 기존 client가 있으면 중복 실행하지 않습니다.

## gz-nav-sim 통신 계약

`gz-nav-sim` hardware mode와 이 repo의 Pi runtime은 아래 계약만 공유합니다.
Pi는 ROS 2, Nav2, SLAM, Foxglove, 관제 web/backend/frontend를 실행하지 않고,
compute PC의 rosbridge websocket에 붙는 lightweight robot I/O만 담당합니다.

- input: `/xlerobot/cmd_vel`, `/xlerobot/teleop/joint_targets`
- output: `/xlerobot/io_status`, `/xlerobot/joint_states`, `/xlerobot/scan`
- RGB-D/IMU: `/xlerobot/head_camera/color/image`,
  `/xlerobot/head_camera/depth/image`, `/xlerobot/head_camera/imu`
- video side channel: RTSP/H.264 or binary RGB-D. rosbridge JSON으로 bulk
  image/video를 밀지 않습니다.
- base: local 3-wheel holonomic Feetech/ST3215 contract. 2-wheel/mecanum
  upstream examples are not active unless explicit config says otherwise.

`start_rosbridge_client.sh`와 `run_xlerobot_rosbridge_io.sh`는
`ROSBRIDGE_HOST`/`ROSBRIDGE_PORT` 또는 `ROSBRIDGE_URI`를 우선 사용합니다.
고정 Tailscale IP에 의존하지 않습니다.

Pi가 꺼져 있어 `ssh pi@lekiwi`가 실패하면 deployment/hardware smoke는
`blocked-by-pi-power`로 남기고, local docs/tests/PR 작업을 먼저 진행합니다.

```bash
cd /home/pi/indoory_ros
./start_rosbridge_client.sh
```

기존 client를 재시작해서 새로 붙이려면:

```bash
cd /home/pi/indoory_ros
RESTART_ROSBRIDGE_CLIENT=1 ./start_rosbridge_client.sh
```

Compute PC IP를 지정해서 Pi stack을 실행합니다.

```bash
COMPUTE_PC_HOST=192.168.0.10 /home/pi/indoory_ros/scripts/start_pi_bridge_stack.sh
```

또는 URL을 직접 지정합니다.

```bash
ROSBRIDGE_URL=ws://192.168.0.10:9090 /home/pi/indoory_ros/scripts/start_pi_bridge_stack.sh
```

base host가 이미 실행 중이면 client만 실행할 수 있습니다. 이 스크립트는 기존 client가 있으면 새로 만들지 않습니다.

```bash
ROSBRIDGE_URL=ws://192.168.0.10:9090 /home/pi/indoory_ros/scripts/start_pi_rosbridge_client_once.sh
```

기존 client를 새 URL로 교체하려면:

```bash
RESTART_ROSBRIDGE_CLIENT=1 ROSBRIDGE_URL=ws://192.168.0.10:9090 \
  /home/pi/indoory_ros/scripts/start_pi_rosbridge_client_once.sh
```

정리:

```bash
/home/pi/indoory_ros/scripts/stop_pi_bridge_stack.sh
```

`Address already in use (tcp://*:5555)`가 나오면 기존 base host가 이미 떠 있는 상태입니다. 최신 `start_pi_bridge_stack.sh`는 기본적으로 기존 base host를 재사용하고, 강제로 실패시키고 싶으면 `BASE_REUSE_EXISTING=0`을 지정합니다.

## Topic Bridge

Pi client가 subscribe:

- `/xlerobot/cmd_vel` (`geometry_msgs/Twist`)

Pi client가 publish:

- `/xlerobot/odom` (`nav_msgs/Odometry`)
- `/xlerobot/scan` (`sensor_msgs/LaserScan`) when `ENABLE_LIDAR=1`
- `/xlerobot/camera/front/image/compressed` (`sensor_msgs/CompressedImage`) when `ENABLE_CAMERA=1`
- `/tf` (`tf2_msgs/TFMessage`)
- `/xlerobot/camera/<key>/image/compressed` if LeRobot observation images exist

`/xlerobot/cmd_vel.angular.z`는 ROS 표준대로 rad/s이고, Pi 내부 Feetech host로 보낼 때 deg/s로 변환됩니다.

## 선택 센서

USB camera:

```bash
ENABLE_CAMERA=1 CAMERA_DEVICE=/dev/video0 CAMERA_TOPIC=/xlerobot/camera/front/image/compressed \
  ROSBRIDGE_URL=ws://192.168.0.10:9090 \
  /home/pi/indoory_ros/scripts/start_pi_bridge_stack.sh
```

Compute PC 확인:

```bash
ros2 topic hz /xlerobot/camera/front/image/compressed
```

RPLIDAR:

```bash
ENABLE_LIDAR=1 RPLIDAR_PORT=/dev/ttyUSB0 ROSBRIDGE_URL=ws://192.168.0.10:9090 \
  /home/pi/indoory_ros/scripts/start_pi_bridge_stack.sh
```

RPLIDAR는 C-series 호환 serial reader를 사용합니다. 라이다 그림에서 앞/뒤가 반대면 `robot/xlerobot_robot_io.env`의 `LIDAR_ANGLE_OFFSET_DEG`를 `0.0` 또는 `180.0`으로 바꿔 확인하세요.

## 로컬 하드웨어 확인

LeRobot 환경:

```bash
/home/pi/.miniforge3/envs/lerobot/bin/python --version
/home/pi/.miniforge3/envs/lerobot/bin/python -c "import zmq, cv2, serial; print('ok')"
```

디바이스:

```bash
ls -l /dev/ttyACM* /dev/ttyUSB* /dev/video*
```

base host만 실행:

```bash
/home/pi/indoory_ros/scripts/start_xlerobot_host.sh
```

관측 확인:

```bash
/home/pi/indoory_ros/scripts/watch_xlerobot_observations.sh
```

정지:

```bash
/home/pi/indoory_ros/scripts/safe_stop_xlerobot.sh
```

짧은 이동 테스트:

```bash
/home/pi/indoory_ros/scripts/test_xlerobot_motion.sh
```

## 안전

base host와 rosbridge client 모두 명령 timeout 후 정지 명령을 보냅니다. 실제 이동 테스트 전에는 주변 공간을 비우고, 별도 터미널에서 아래 명령을 바로 실행할 수 있게 두세요.

```bash
/home/pi/indoory_ros/scripts/safe_stop_xlerobot.sh
```
# indory_ros
