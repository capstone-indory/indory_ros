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

## Pi 실행

이 Pi에서는 워크스페이스 경로에서 아래 스크립트 하나만 실행하면 됩니다. 기존 client가 있으면 중복 실행하지 않습니다.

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
