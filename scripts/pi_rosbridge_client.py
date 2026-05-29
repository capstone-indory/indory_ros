#!/usr/bin/env python3
import argparse
import base64
import hashlib
import json
import logging
import math
import os
import select
import socket
import ssl
import struct
import threading
import time
from typing import Any
from urllib.parse import urlparse

import serial
import zmq


WEBSOCKET_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
ZERO_ACTION = {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}
RPLIDAR_CMD_STOP = 0x25
RPLIDAR_CMD_SCAN = 0x20


class WebSocketClosed(RuntimeError):
    pass


def _clip(value: float, limit: float) -> float:
    if limit <= 0.0:
        return value
    return max(-limit, min(limit, value))


def _yaw_to_quaternion(yaw: float) -> dict[str, float]:
    half = yaw * 0.5
    return {"x": 0.0, "y": 0.0, "z": math.sin(half), "w": math.cos(half)}


def _rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> dict[str, float]:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return {
        "x": sr * cp * cy - cr * sp * sy,
        "y": cr * sp * cy + sr * cp * sy,
        "z": cr * cp * sy - sr * sp * cy,
        "w": cr * cp * cy + sr * sp * sy,
    }


def _stamp() -> dict[str, int]:
    now = time.time()
    sec = int(now)
    return {"sec": sec, "nanosec": int((now - sec) * 1_000_000_000)}


def _header(frame_id: str) -> dict[str, Any]:
    return {"stamp": _stamp(), "frame_id": frame_id}


def _parse_csv(value: str) -> list[str]:
    return [item.strip() for item in value.split(",") if item.strip()]


def _join_topic(prefix: str, *parts: str) -> str:
    cleaned = [prefix.strip("/")]
    cleaned.extend(part.strip("/") for part in parts)
    return "/" + "/".join(part for part in cleaned if part)


def _rplidar_command(command: int, payload: bytes = b"") -> bytes:
    if not payload:
        return bytes([0xA5, command])
    packet = bytearray([0xA5, command, len(payload)])
    packet.extend(payload)
    checksum = 0
    for byte in packet:
        checksum ^= byte
    packet.append(checksum)
    return bytes(packet)


def _parse_rplidar_scan_point(data: bytes) -> tuple[bool, float, float, float] | None:
    if len(data) != 5:
        return None
    b0, b1, b2, b3, b4 = data
    start = bool(b0 & 1)
    inverted_start = bool((b0 >> 1) & 1)
    if start == inverted_start or (b1 & 1) != 1:
        return None

    quality = float(b0 >> 2)
    angle_deg = (((b1 >> 1) | (b2 << 7)) / 64.0) % 360.0
    distance_mm = float((b3 | (b4 << 8)) / 4.0)
    return start, angle_deg, distance_mm, quality


class SimpleWebSocket:
    def __init__(self, url: str, connect_timeout: float = 5.0, read_timeout: float = 5.0):
        self.url = url
        self.connect_timeout = connect_timeout
        self.read_timeout = read_timeout
        self.sock: socket.socket | ssl.SSLSocket | None = None

    def connect(self) -> None:
        parsed = urlparse(self.url)
        if parsed.scheme not in {"ws", "wss"}:
            raise ValueError(f"Unsupported rosbridge URL scheme: {parsed.scheme}")

        host = parsed.hostname
        if not host:
            raise ValueError(f"Missing host in rosbridge URL: {self.url}")

        port = parsed.port or (443 if parsed.scheme == "wss" else 80)
        path = parsed.path or "/"
        if parsed.query:
            path += f"?{parsed.query}"

        raw_sock = socket.create_connection((host, port), timeout=self.connect_timeout)
        if parsed.scheme == "wss":
            context = ssl.create_default_context()
            self.sock = context.wrap_socket(raw_sock, server_hostname=host)
        else:
            self.sock = raw_sock
        self.sock.settimeout(self.read_timeout)

        key = base64.b64encode(os.urandom(16)).decode("ascii")
        host_header = host if parsed.port is None else f"{host}:{port}"
        request = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {host_header}\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n"
            "\r\n"
        )
        self.sock.sendall(request.encode("ascii"))

        response = self._read_http_headers()
        status_line = response.split("\r\n", 1)[0]
        if " 101 " not in status_line:
            raise ConnectionError(f"WebSocket handshake failed: {status_line}")

        headers: dict[str, str] = {}
        for line in response.split("\r\n")[1:]:
            if ":" in line:
                name, value = line.split(":", 1)
                headers[name.strip().lower()] = value.strip()

        expected_accept = base64.b64encode(
            hashlib.sha1((key + WEBSOCKET_GUID).encode("ascii")).digest()
        ).decode("ascii")
        if headers.get("sec-websocket-accept") != expected_accept:
            raise ConnectionError("WebSocket handshake failed: invalid Sec-WebSocket-Accept")

    def close(self) -> None:
        if self.sock is None:
            return
        try:
            self._send_frame(0x8, b"")
        except OSError:
            pass
        try:
            self.sock.close()
        finally:
            self.sock = None

    def send_json(self, payload: dict[str, Any]) -> None:
        data = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("utf-8")
        self._send_frame(0x1, data)

    def recv_json(self, timeout: float) -> dict[str, Any] | None:
        text = self.recv_text(timeout)
        if text is None:
            return None
        return json.loads(text)

    def recv_text(self, timeout: float) -> str | None:
        if self.sock is None:
            raise WebSocketClosed("WebSocket is not connected")

        ready, _, _ = select.select([self.sock], [], [], timeout)
        if not ready:
            return None

        opcode, fin, payload = self._recv_frame()
        if opcode == 0x8:
            raise WebSocketClosed("Remote WebSocket closed")
        if opcode == 0x9:
            self._send_frame(0xA, payload)
            return None
        if opcode == 0xA:
            return None
        if opcode != 0x1:
            return None

        chunks = [payload]
        while not fin:
            opcode, fin, payload = self._recv_frame()
            if opcode == 0x8:
                raise WebSocketClosed("Remote WebSocket closed")
            if opcode != 0x0:
                raise WebSocketClosed("Unexpected fragmented WebSocket frame")
            chunks.append(payload)
        return b"".join(chunks).decode("utf-8")

    def _read_http_headers(self) -> str:
        chunks: list[bytes] = []
        data = b""
        while b"\r\n\r\n" not in data:
            chunk = self._recv_exact(1)
            chunks.append(chunk)
            data = b"".join(chunks)
            if len(data) > 16384:
                raise ConnectionError("WebSocket handshake response is too large")
        return data.decode("iso-8859-1")

    def _recv_exact(self, size: int) -> bytes:
        if self.sock is None:
            raise WebSocketClosed("WebSocket is not connected")
        data = bytearray()
        while len(data) < size:
            chunk = self.sock.recv(size - len(data))
            if not chunk:
                raise WebSocketClosed("Remote WebSocket closed")
            data.extend(chunk)
        return bytes(data)

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        if self.sock is None:
            raise WebSocketClosed("WebSocket is not connected")

        first = 0x80 | opcode
        length = len(payload)
        if length < 126:
            header = struct.pack("!BB", first, 0x80 | length)
        elif length <= 0xFFFF:
            header = struct.pack("!BBH", first, 0x80 | 126, length)
        else:
            header = struct.pack("!BBQ", first, 0x80 | 127, length)

        mask = os.urandom(4)
        masked = bytes(byte ^ mask[index % 4] for index, byte in enumerate(payload))
        self.sock.sendall(header + mask + masked)

    def _recv_frame(self) -> tuple[int, bool, bytes]:
        first, second = self._recv_exact(2)
        fin = bool(first & 0x80)
        opcode = first & 0x0F
        masked = bool(second & 0x80)
        length = second & 0x7F
        if length == 126:
            length = struct.unpack("!H", self._recv_exact(2))[0]
        elif length == 127:
            length = struct.unpack("!Q", self._recv_exact(8))[0]

        mask = self._recv_exact(4) if masked else b""
        payload = self._recv_exact(length) if length else b""
        if masked:
            payload = bytes(byte ^ mask[index % 4] for index, byte in enumerate(payload))
        return opcode, fin, payload


class LocalZmqBase:
    def __init__(self, command_host: str, command_port: int, observation_host: str, observation_port: int):
        self.context = zmq.Context()
        self.cmd_socket = self.context.socket(zmq.PUSH)
        self.cmd_socket.setsockopt(zmq.CONFLATE, 1)
        self.cmd_socket.connect(f"tcp://{command_host}:{command_port}")

        self.obs_socket = self.context.socket(zmq.PULL)
        self.obs_socket.setsockopt(zmq.CONFLATE, 1)
        self.obs_socket.connect(f"tcp://{observation_host}:{observation_port}")

        self.poller = zmq.Poller()
        self.poller.register(self.obs_socket, zmq.POLLIN)

    def close(self) -> None:
        try:
            self.send_action(ZERO_ACTION)
        except zmq.ZMQError:
            logging.debug("Could not send final local stop command", exc_info=True)
        finally:
            self.cmd_socket.close(0)
            self.obs_socket.close(0)
            self.context.term()

    def stop_safely(self) -> None:
        try:
            self.send_action(ZERO_ACTION)
        except zmq.ZMQError:
            logging.debug("Could not send local stop command", exc_info=True)

    def send_action(self, action: dict[str, float]) -> None:
        self.cmd_socket.send_string(json.dumps(action), flags=zmq.NOBLOCK)

    def recv_latest_observation(self) -> dict[str, Any] | None:
        latest = None
        while True:
            events = dict(self.poller.poll(0))
            if self.obs_socket not in events:
                break
            latest = self.obs_socket.recv_string(flags=zmq.NOBLOCK)
        if latest is None:
            return None
        return json.loads(latest)


class OdomIntegrator:
    def __init__(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_time = time.monotonic()

    def update(self, observation: dict[str, Any]) -> tuple[float, float, float, float, float, float]:
        now = time.monotonic()
        dt = max(0.0, now - self.last_time)
        self.last_time = now

        vx = float(observation.get("x.vel", 0.0))
        vy = float(observation.get("y.vel", 0.0))
        wz = math.radians(float(observation.get("theta.vel", 0.0)))

        self.yaw += wz * dt
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        self.x += (vx * cos_yaw - vy * sin_yaw) * dt
        self.y += (vx * sin_yaw + vy * cos_yaw) * dt
        return self.x, self.y, self.yaw, vx, vy, wz


class CameraPublisher:
    def __init__(
        self,
        device: str,
        topic: str,
        frame_id: str,
        rate_hz: float,
        width: int,
        height: int,
        jpeg_quality: int,
    ):
        self.device = device
        self.topic = topic
        self.frame_id = frame_id
        self.period = 1.0 / max(rate_hz, 0.1)
        self.width = width
        self.height = height
        self.jpeg_quality = max(1, min(100, jpeg_quality))
        self.cv2 = None
        self.capture = None
        self.next_time = 0.0

    def start(self) -> bool:
        try:
            import cv2
        except ImportError:
            logging.error("OpenCV is not installed; camera publishing is disabled")
            return False

        device: int | str
        device = int(self.device) if self.device.isdigit() else self.device
        capture = cv2.VideoCapture(device)
        if not capture.isOpened():
            logging.error("Could not open camera device %s; camera publishing is disabled", self.device)
            capture.release()
            return False

        if self.width > 0:
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        if self.height > 0:
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)

        self.cv2 = cv2
        self.capture = capture
        return True

    def close(self) -> None:
        if self.capture is not None:
            self.capture.release()
            self.capture = None

    def maybe_message(self, now: float) -> dict[str, Any] | None:
        if self.capture is None or self.cv2 is None or now < self.next_time:
            return None
        self.next_time = now + self.period

        ok, frame = self.capture.read()
        if not ok:
            logging.warning("Camera read failed from %s", self.device)
            return None

        ok, encoded = self.cv2.imencode(".jpg", frame, [self.cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            logging.warning("Camera JPEG encode failed")
            return None

        return {
            "header": _header(self.frame_id),
            "format": "jpeg",
            "data": base64.b64encode(encoded.tobytes()).decode("ascii"),
        }


class RealSensePublisher:
    def __init__(
        self,
        color_topic: str,
        depth_topic: str,
        imu_topic: str,
        color_frame_id: str,
        depth_frame_id: str,
        imu_frame_id: str,
        width: int,
        height: int,
        stream_fps: int,
        color_rate_hz: float,
        depth_rate_hz: float,
        imu_rate_hz: float,
        jpeg_quality: int,
        enable_depth: bool,
        enable_imu: bool,
        align_depth_to_color: bool,
    ):
        self.color_topic = color_topic
        self.depth_topic = depth_topic
        self.imu_topic = imu_topic
        self.color_frame_id = color_frame_id
        self.depth_frame_id = depth_frame_id
        self.imu_frame_id = imu_frame_id
        self.width = width
        self.height = height
        self.stream_fps = stream_fps
        self.color_period = 1.0 / max(color_rate_hz, 0.1)
        self.depth_period = 1.0 / max(depth_rate_hz, 0.1)
        self.imu_period = 1.0 / max(imu_rate_hz, 0.1)
        self.jpeg_quality = max(1, min(100, jpeg_quality))
        self.enable_depth = enable_depth
        self.enable_imu = enable_imu
        self.align_depth_to_color = align_depth_to_color
        self.lock = threading.Lock()
        self.messages: list[tuple[str, dict[str, Any]]] = []
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None
        self.pipeline = None
        self.align = None
        self.rs = None
        self.cv2 = None
        self.np = None
        self.latest_accel = None
        self.latest_gyro = None
        self.next_color_time = 0.0
        self.next_depth_time = 0.0
        self.next_imu_time = 0.0

    def start(self) -> bool:
        try:
            import cv2
            import numpy as np
            import pyrealsense2 as rs
        except ImportError:
            logging.exception("RealSense dependencies are missing; RealSense publishing is disabled")
            return False

        self.cv2 = cv2
        self.np = np
        self.rs = rs
        if self.enable_imu and not self._motion_streams_available():
            logging.warning("RealSense IMU streams are not available; continuing with RGB-D only")
            self.enable_imu = False
        self.thread = threading.Thread(target=self._read_loop, name="realsense-reader", daemon=True)
        self.thread.start()
        return True

    def _motion_streams_available(self) -> bool:
        assert self.rs is not None
        try:
            for dev in self.rs.context().query_devices():
                found_accel = False
                found_gyro = False
                for sensor in dev.query_sensors():
                    for profile in sensor.get_stream_profiles():
                        stream_type = profile.stream_type()
                        found_accel = found_accel or stream_type == self.rs.stream.accel
                        found_gyro = found_gyro or stream_type == self.rs.stream.gyro
                if found_accel and found_gyro:
                    return True
        except Exception:
            logging.debug("RealSense IMU profile check failed", exc_info=True)
        return False

    def close(self) -> None:
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
        if self.pipeline is not None:
            try:
                self.pipeline.stop()
            except Exception:
                logging.debug("RealSense pipeline stop failed", exc_info=True)
            self.pipeline = None

    def pop_messages(self) -> list[tuple[str, dict[str, Any]]]:
        with self.lock:
            messages = list(self.messages)
            self.messages.clear()
        return messages

    def advertised_topics(self) -> list[tuple[str, str]]:
        topics = [(self.color_topic, "sensor_msgs/CompressedImage")]
        if self.enable_depth:
            topics.append((self.depth_topic, "sensor_msgs/CompressedImage"))
        if self.enable_imu:
            topics.append((self.imu_topic, "sensor_msgs/Imu"))
        return topics

    def _read_loop(self) -> None:
        assert self.rs is not None
        failures = 0
        while not self.stop_event.is_set():
            try:
                self._start_pipeline()
                failures = 0
                while not self.stop_event.is_set():
                    frames = self.pipeline.wait_for_frames(timeout_ms=1000)
                    if self.align is not None:
                        frames = self.align.process(frames)
                    now = time.monotonic()
                    self._process_motion_frames(frames, now)
                    self._process_image_frames(frames, now)
            except Exception:
                if not self.stop_event.is_set():
                    failures += 1
                    logging.error("RealSense read failed (%s/%s); retrying", failures, 3)
                    logging.debug("RealSense read traceback", exc_info=True)
                    self._stop_pipeline()
                    if failures >= 3:
                        logging.error("Disabling RealSense publisher after repeated read failures")
                        return
                    time.sleep(1.0)
        self._stop_pipeline()

    def _start_pipeline(self) -> None:
        assert self.rs is not None
        pipeline = self.rs.pipeline()
        config = self._pipeline_config(self.enable_imu)
        try:
            pipeline.start(config)
        except Exception:
            if not self.enable_imu:
                raise
            logging.warning("RealSense pipeline failed with IMU enabled; retrying RGB-D only", exc_info=True)
            self.enable_imu = False
            pipeline = self.rs.pipeline()
            config = self._pipeline_config(False)
            pipeline.start(config)
        self.pipeline = pipeline
        self.align = self.rs.align(self.rs.stream.color) if self.align_depth_to_color else None
        logging.info(
            "RealSense started: color %sx%s@%s, depth=%s, imu=%s, align_depth_to_color=%s",
            self.width,
            self.height,
            self.stream_fps,
            self.enable_depth,
            self.enable_imu,
            self.align_depth_to_color,
        )

    def _pipeline_config(self, enable_imu: bool) -> Any:
        assert self.rs is not None
        config = self.rs.config()
        config.enable_stream(self.rs.stream.color, self.width, self.height, self.rs.format.bgr8, self.stream_fps)
        if self.enable_depth:
            config.enable_stream(self.rs.stream.depth, self.width, self.height, self.rs.format.z16, self.stream_fps)
        if enable_imu:
            self._enable_motion_stream(config, self.rs.stream.accel)
            self._enable_motion_stream(config, self.rs.stream.gyro)
        return config

    def _enable_motion_stream(self, config: Any, stream: Any) -> None:
        assert self.rs is not None
        try:
            config.enable_stream(stream, self.rs.format.motion_xyz32f)
        except TypeError:
            config.enable_stream(stream)

    def _stop_pipeline(self) -> None:
        if self.pipeline is not None:
            try:
                self.pipeline.stop()
            except Exception:
                logging.debug("RealSense pipeline stop failed", exc_info=True)
            self.pipeline = None
            self.align = None

    def _process_image_frames(self, frames: Any, now: float) -> None:
        if now >= self.next_color_time:
            color_frame = frames.get_color_frame()
            if color_frame:
                self.next_color_time = now + self.color_period
                msg = self._compressed_color_message(color_frame)
                if msg is not None:
                    self._queue(self.color_topic, msg)

        if self.enable_depth and now >= self.next_depth_time:
            depth_frame = frames.get_depth_frame()
            if depth_frame:
                self.next_depth_time = now + self.depth_period
                msg = self._compressed_depth_message(depth_frame)
                if msg is not None:
                    self._queue(self.depth_topic, msg)

    def _process_motion_frames(self, frames: Any, now: float) -> None:
        if not self.enable_imu:
            return
        assert self.rs is not None
        for frame in frames:
            profile = frame.get_profile()
            stream_type = profile.stream_type()
            if stream_type not in (self.rs.stream.accel, self.rs.stream.gyro):
                continue
            motion = frame.as_motion_frame()
            if not motion:
                continue
            data = motion.get_motion_data()
            if stream_type == self.rs.stream.accel:
                self.latest_accel = data
            elif stream_type == self.rs.stream.gyro:
                self.latest_gyro = data

        if now >= self.next_imu_time and (self.latest_accel is not None or self.latest_gyro is not None):
            self.next_imu_time = now + self.imu_period
            self._queue(self.imu_topic, self._imu_message())

    def _compressed_color_message(self, color_frame: Any) -> dict[str, Any] | None:
        assert self.cv2 is not None and self.np is not None
        image = self.np.asanyarray(color_frame.get_data())
        ok, encoded = self.cv2.imencode(".jpg", image, [self.cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            logging.warning("RealSense color JPEG encode failed")
            return None
        return {
            "header": _header(self.color_frame_id),
            "format": "bgr8; jpeg",
            "data": base64.b64encode(encoded.tobytes()).decode("ascii"),
        }

    def _compressed_depth_message(self, depth_frame: Any) -> dict[str, Any] | None:
        assert self.cv2 is not None and self.np is not None
        depth = self.np.asanyarray(depth_frame.get_data())
        ok, encoded = self.cv2.imencode(".png", depth)
        if not ok:
            logging.warning("RealSense depth PNG encode failed")
            return None
        return {
            "header": _header(self.depth_frame_id),
            "format": "16UC1; png",
            "data": base64.b64encode(encoded.tobytes()).decode("ascii"),
        }

    def _imu_message(self) -> dict[str, Any]:
        gyro = self.latest_gyro
        accel = self.latest_accel
        return {
            "header": _header(self.imu_frame_id),
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            "orientation_covariance": [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "angular_velocity": {
                "x": float(getattr(gyro, "x", 0.0)) if gyro is not None else 0.0,
                "y": float(getattr(gyro, "y", 0.0)) if gyro is not None else 0.0,
                "z": float(getattr(gyro, "z", 0.0)) if gyro is not None else 0.0,
            },
            "angular_velocity_covariance": [0.0] * 9,
            "linear_acceleration": {
                "x": float(getattr(accel, "x", 0.0)) if accel is not None else 0.0,
                "y": float(getattr(accel, "y", 0.0)) if accel is not None else 0.0,
                "z": float(getattr(accel, "z", 0.0)) if accel is not None else 0.0,
            },
            "linear_acceleration_covariance": [0.0] * 9,
        }

    def _queue(self, topic: str, msg: dict[str, Any]) -> None:
        with self.lock:
            self.messages.append((topic, msg))
            if len(self.messages) > 32:
                del self.messages[: len(self.messages) - 32]


class RplidarPublisher:
    def __init__(
        self,
        port: str,
        topic: str,
        frame_id: str,
        rate_hz: float,
        baudrate: int,
        angle_offset_deg: float,
        bins: int,
        range_min: float,
        range_max: float,
    ):
        self.port = port
        self.topic = topic
        self.frame_id = frame_id
        self.period = 1.0 / max(rate_hz, 0.1)
        self.baudrate = baudrate
        self.angle_offset_deg = angle_offset_deg
        self.bins = max(90, bins)
        self.range_min = range_min
        self.range_max = range_max
        self.scan_time = self.period
        self.next_time = 0.0
        self.latest_scan: list[tuple[float, float, float]] | None = None
        self.lock = threading.Lock()
        self.thread: threading.Thread | None = None
        self.stop_event = threading.Event()
        self.lidar = None

    def start(self) -> bool:
        self.thread = threading.Thread(target=self._read_loop, name="rplidar-reader", daemon=True)
        self.thread.start()
        return True

    def close(self) -> None:
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
        if self.lidar is not None:
            try:
                self._send_lidar_command(RPLIDAR_CMD_STOP)
                self.lidar.close()
            except Exception:
                logging.exception("Failed to close RPLIDAR cleanly")

    def maybe_message(self, now: float) -> dict[str, Any] | None:
        if now < self.next_time:
            return None
        self.next_time = now + self.period

        with self.lock:
            scan = list(self.latest_scan) if self.latest_scan is not None else None
        if not scan:
            return None

        no_return = self.range_max + 1.0
        ranges = [no_return] * self.bins
        intensities = [0.0] * self.bins
        for quality, angle_deg, distance_mm in scan:
            distance_m = float(distance_mm) / 1000.0
            if distance_m < self.range_min or distance_m > self.range_max:
                continue
            corrected_angle = (float(angle_deg) + self.angle_offset_deg) % 360.0
            index = int(corrected_angle / 360.0 * self.bins)
            index = min(self.bins - 1, max(0, index))
            if ranges[index] == no_return or distance_m < ranges[index]:
                ranges[index] = distance_m
                intensities[index] = float(quality)

        angle_increment = (2.0 * math.pi) / self.bins
        return {
            "header": _header(self.frame_id),
            "angle_min": 0.0,
            "angle_max": 2.0 * math.pi - angle_increment,
            "angle_increment": angle_increment,
            "time_increment": 0.0,
            "scan_time": self.scan_time,
            "range_min": self.range_min,
            "range_max": self.range_max,
            "ranges": ranges,
            "intensities": intensities,
        }

    def _read_loop(self) -> None:
        failures = 0
        while not self.stop_event.is_set():
            try:
                logging.info(
                    "Opening RPLIDAR on %s at %s baud, angle offset %.1f deg",
                    self.port,
                    self.baudrate,
                    self.angle_offset_deg,
                )
                with serial.Serial(self.port, self.baudrate, timeout=0.02, write_timeout=0.5) as lidar:
                    self.lidar = lidar
                    lidar.dtr = False
                    lidar.rts = False
                    time.sleep(0.1)
                    self._send_lidar_command(RPLIDAR_CMD_STOP)
                    time.sleep(0.1)
                    self._start_scan()
                    self._read_scans()
                    failures = 0
            except Exception:
                if not self.stop_event.is_set():
                    failures += 1
                    logging.error(
                        "RPLIDAR read failed on %s at %s baud (%s/%s): check port, baudrate, and power",
                        self.port,
                        self.baudrate,
                        failures,
                        3,
                    )
                    logging.debug("RPLIDAR read traceback", exc_info=True)
                    try:
                        if self.lidar is not None:
                            self._send_lidar_command(RPLIDAR_CMD_STOP)
                    except Exception:
                        logging.debug("RPLIDAR stop after failure failed", exc_info=True)
                    if failures >= 3:
                        logging.error("Disabling RPLIDAR publisher after repeated read failures")
                        return
                    time.sleep(1.0)
            finally:
                self.lidar = None

    def _send_lidar_command(self, command: int) -> None:
        assert self.lidar is not None
        self.lidar.write(_rplidar_command(command))
        self.lidar.flush()

    def _read_lidar_descriptor(self, timeout: float = 1.0) -> dict[str, int] | None:
        assert self.lidar is not None
        deadline = time.monotonic() + timeout
        window = bytearray()
        while time.monotonic() < deadline and not self.stop_event.is_set():
            byte = self.lidar.read(1)
            if not byte:
                continue
            window.extend(byte)
            while len(window) >= 2 and not (window[0] == 0xA5 and window[1] == 0x5A):
                del window[0]
            if len(window) == 7:
                raw_len = int.from_bytes(window[2:6], "little")
                return {
                    "size": raw_len & 0x3FFFFFFF,
                    "mode": (raw_len >> 30) & 0x03,
                    "type": window[6],
                }
        return None

    def _start_scan(self) -> None:
        assert self.lidar is not None
        self.lidar.reset_input_buffer()
        self._send_lidar_command(RPLIDAR_CMD_SCAN)
        descriptor = self._read_lidar_descriptor(1.0)
        if descriptor is None:
            raise RuntimeError("scan descriptor timeout")
        if descriptor["size"] != 5 or descriptor["type"] != 0x81:
            raise RuntimeError(
                f"unexpected scan descriptor: size={descriptor['size']} type=0x{descriptor['type']:02x}"
            )

    def _read_scans(self) -> None:
        assert self.lidar is not None
        current: list[tuple[float, float, float]] = []
        buffer = bytearray()
        rotation_started_at: float | None = None

        while not self.stop_event.is_set():
            chunk = self.lidar.read(4096)
            if not chunk:
                continue
            buffer.extend(chunk)
            while len(buffer) >= 5:
                raw = bytes(buffer[:5])
                del buffer[:5]
                parsed = _parse_rplidar_scan_point(raw)
                if parsed is None:
                    continue
                start, angle_deg, distance_mm, quality = parsed
                now = time.monotonic()
                if start:
                    if len(current) > 30:
                        if rotation_started_at is not None:
                            elapsed = max(now - rotation_started_at, 1e-6)
                            self.scan_time = elapsed
                        with self.lock:
                            self.latest_scan = current
                    current = []
                    rotation_started_at = now
                if distance_mm > 0.0:
                    current.append((quality, angle_deg, distance_mm))


class PiRosbridgeBridge:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.base = LocalZmqBase(args.command_host, args.command_port, args.observation_host, args.observation_port)
        self.odom = OdomIntegrator()
        self.ws: SimpleWebSocket | None = None
        self.latest_action = ZERO_ACTION.copy()
        self.latest_cmd_time = 0.0
        self.next_command_time = 0.0
        self.sent_stale_zero = True
        self.next_static_tf_time = 0.0
        self.observation_image_keys = _parse_csv(args.observation_image_keys)
        self.observation_image_topic_prefix = args.observation_image_topic_prefix

        self.realsense: RealSensePublisher | None = None
        if args.enable_realsense:
            realsense = RealSensePublisher(
                args.realsense_color_topic,
                args.realsense_depth_topic,
                args.realsense_imu_topic,
                args.realsense_color_frame_id,
                args.realsense_depth_frame_id,
                args.realsense_imu_frame_id,
                args.realsense_width,
                args.realsense_height,
                args.realsense_stream_fps,
                args.realsense_color_rate_hz,
                args.realsense_depth_rate_hz,
                args.realsense_imu_rate_hz,
                args.realsense_jpeg_quality,
                args.realsense_enable_depth,
                args.realsense_enable_imu,
                args.realsense_align_depth_to_color,
            )
            if realsense.start():
                self.realsense = realsense

        self.camera: CameraPublisher | None = None
        if args.enable_camera and self.realsense is None:
            camera = CameraPublisher(
                args.camera_device,
                args.camera_topic,
                args.camera_frame_id,
                args.camera_rate_hz,
                args.camera_width,
                args.camera_height,
                args.camera_jpeg_quality,
            )
            if camera.start():
                self.camera = camera

        self.lidar: RplidarPublisher | None = None
        if args.enable_lidar:
            lidar = RplidarPublisher(
                args.lidar_port,
                args.scan_topic,
                args.lidar_frame_id,
                args.scan_rate_hz,
                args.lidar_baudrate,
                args.lidar_angle_offset_deg,
                args.scan_bins,
                args.lidar_range_min,
                args.lidar_range_max,
            )
            if lidar.start():
                self.lidar = lidar

    def close(self) -> None:
        self.base.stop_safely()
        if self.ws is not None:
            self.ws.close()
            self.ws = None
        if self.realsense is not None:
            self.realsense.close()
        if self.camera is not None:
            self.camera.close()
        if self.lidar is not None:
            self.lidar.close()
        self.base.close()

    def spin(self) -> None:
        while True:
            try:
                self._connect_rosbridge()
                self._connected_loop()
            except KeyboardInterrupt:
                raise
            except Exception as exc:
                logging.warning("rosbridge connection lost: %s", exc)
                self.base.stop_safely()
                if self.ws is not None:
                    self.ws.close()
                    self.ws = None
                time.sleep(self.args.reconnect_s)

    def _connect_rosbridge(self) -> None:
        while self.ws is None:
            try:
                logging.info("Connecting to rosbridge at %s", self.args.rosbridge_url)
                ws = SimpleWebSocket(self.args.rosbridge_url, self.args.connect_timeout_s)
                ws.connect()
                self.ws = ws
                self._setup_rosbridge_topics()
                logging.info("Connected to rosbridge")
            except KeyboardInterrupt:
                raise
            except Exception as exc:
                if self.ws is not None:
                    self.ws.close()
                    self.ws = None
                logging.warning("Could not connect to rosbridge: %s", exc)
                time.sleep(self.args.reconnect_s)

    def _setup_rosbridge_topics(self) -> None:
        assert self.ws is not None
        self.ws.send_json({"op": "subscribe", "topic": self.args.cmd_vel_topic, "type": "geometry_msgs/Twist"})
        self.ws.send_json({"op": "advertise", "topic": self.args.odom_topic, "type": "nav_msgs/Odometry"})
        if self.args.publish_tf:
            self.ws.send_json({"op": "advertise", "topic": self.args.tf_topic, "type": "tf2_msgs/TFMessage"})
            self.ws.send_json(
                {
                    "op": "advertise",
                    "topic": self.args.tf_static_topic,
                    "type": "tf2_msgs/TFMessage",
                    "latch": True,
                }
            )
            self._publish_static_tf()
        for key in self.observation_image_keys:
            self.ws.send_json(
                {
                    "op": "advertise",
                    "topic": _join_topic(self.observation_image_topic_prefix, key, "image/compressed"),
                    "type": "sensor_msgs/CompressedImage",
                }
            )
        if self.camera is not None:
            self.ws.send_json(
                {"op": "advertise", "topic": self.camera.topic, "type": "sensor_msgs/CompressedImage"}
            )
        if self.realsense is not None:
            for topic, msg_type in self.realsense.advertised_topics():
                self.ws.send_json({"op": "advertise", "topic": topic, "type": msg_type})
        if self.lidar is not None:
            self.ws.send_json({"op": "advertise", "topic": self.lidar.topic, "type": "sensor_msgs/LaserScan"})

    def _connected_loop(self) -> None:
        assert self.ws is not None
        loop_period = 1.0 / max(self.args.loop_hz, 1.0)
        while True:
            started = time.monotonic()
            self._drain_rosbridge_messages()
            self._send_periodic_command(started)
            self._publish_static_tf_periodically(started)
            self._publish_observation()
            self._publish_optional_sensors(started)
            elapsed = time.monotonic() - started
            time.sleep(max(0.0, loop_period - elapsed))

    def _drain_rosbridge_messages(self) -> None:
        assert self.ws is not None
        while True:
            envelope = self.ws.recv_json(timeout=0.0)
            if envelope is None:
                return
            if envelope.get("op") != "publish" or envelope.get("topic") != self.args.cmd_vel_topic:
                continue
            self.latest_action = self._twist_to_action(envelope.get("msg", {}))
            now = time.monotonic()
            self.latest_cmd_time = now
            self.sent_stale_zero = False
            self._send_base_command(self.latest_action)
            self.next_command_time = now + (1.0 / max(self.args.command_rate_hz, 1.0))

    def _twist_to_action(self, msg: dict[str, Any]) -> dict[str, float]:
        linear = msg.get("linear") or {}
        angular = msg.get("angular") or {}
        return {
            "x.vel": _clip(float(linear.get("x", 0.0)), self.args.max_linear_x),
            "y.vel": _clip(float(linear.get("y", 0.0)), self.args.max_linear_y),
            "theta.vel": math.degrees(_clip(float(angular.get("z", 0.0)), self.args.max_angular_z)),
        }

    def _send_periodic_command(self, now: float) -> None:
        if now < self.next_command_time:
            return
        self.next_command_time = now + (1.0 / max(self.args.command_rate_hz, 1.0))

        if now - self.latest_cmd_time > self.args.command_timeout_s:
            if self.sent_stale_zero:
                return
            action = ZERO_ACTION
            self.sent_stale_zero = True
        else:
            action = self.latest_action
            self.sent_stale_zero = False

        self._send_base_command(action)

    def _send_base_command(self, action: dict[str, float]) -> None:
        try:
            self.base.send_action(action)
        except zmq.Again:
            logging.warning("Local ZMQ command socket is busy; dropping command")

    def _publish_observation(self) -> None:
        observation = self.base.recv_latest_observation()
        if observation is None:
            return
        x, y, yaw, vx, vy, wz = self.odom.update(observation)
        odom_msg = self._odom_message(x, y, yaw, vx, vy, wz)
        self._publish(self.args.odom_topic, odom_msg)

        if self.args.publish_tf:
            self._publish(self.args.tf_topic, self._tf_message(x, y, yaw))

        for key in self.observation_image_keys:
            encoded = observation.get(key)
            if isinstance(encoded, str) and encoded:
                self._publish(
                    _join_topic(self.observation_image_topic_prefix, key, "image/compressed"),
                    {"header": _header(f"{key}_camera"), "format": "jpeg", "data": encoded},
                )

    def _publish_optional_sensors(self, now: float) -> None:
        if self.camera is not None:
            msg = self.camera.maybe_message(now)
            if msg is not None:
                self._publish(self.camera.topic, msg)
        if self.realsense is not None:
            for topic, msg in self.realsense.pop_messages():
                self._publish(topic, msg)
        if self.lidar is not None:
            msg = self.lidar.maybe_message(now)
            if msg is not None:
                self._publish(self.lidar.topic, msg)

    def _publish_static_tf_periodically(self, now: float) -> None:
        if not self.args.publish_tf or now < self.next_static_tf_time:
            return
        self.next_static_tf_time = now + max(1.0, self.args.static_tf_rate_s)
        self._publish_static_tf()

    def _publish_static_tf(self) -> None:
        if not self.args.publish_tf:
            return
        transforms = []
        if self.args.publish_lidar_tf:
            transforms.append(
                self._static_transform_message(
                    self.args.base_frame_id,
                    self.args.lidar_frame_id,
                    self.args.lidar_x,
                    self.args.lidar_y,
                    self.args.lidar_z,
                    self.args.lidar_roll,
                    self.args.lidar_pitch,
                    self.args.lidar_yaw,
                )
            )
        if transforms:
            self._publish(self.args.tf_static_topic, {"transforms": transforms})

    def _publish(self, topic: str, msg: dict[str, Any]) -> None:
        assert self.ws is not None
        self.ws.send_json({"op": "publish", "topic": topic, "msg": msg})

    def _odom_message(self, x: float, y: float, yaw: float, vx: float, vy: float, wz: float) -> dict[str, Any]:
        return {
            "header": _header(self.args.odom_frame_id),
            "child_frame_id": self.args.base_frame_id,
            "pose": {
                "pose": {
                    "position": {"x": x, "y": y, "z": 0.0},
                    "orientation": _yaw_to_quaternion(yaw),
                },
                "covariance": [0.0] * 36,
            },
            "twist": {
                "twist": {
                    "linear": {"x": vx, "y": vy, "z": 0.0},
                    "angular": {"x": 0.0, "y": 0.0, "z": wz},
                },
                "covariance": [0.0] * 36,
            },
        }

    def _tf_message(self, x: float, y: float, yaw: float) -> dict[str, Any]:
        return {
            "transforms": [
                {
                    "header": _header(self.args.odom_frame_id),
                    "child_frame_id": self.args.base_frame_id,
                    "transform": {
                        "translation": {"x": x, "y": y, "z": 0.0},
                        "rotation": _yaw_to_quaternion(yaw),
                    },
                }
            ]
        }

    def _static_transform_message(
        self,
        parent_frame_id: str,
        child_frame_id: str,
        x: float,
        y: float,
        z: float,
        roll: float,
        pitch: float,
        yaw: float,
    ) -> dict[str, Any]:
        return {
            "header": _header(parent_frame_id),
            "child_frame_id": child_frame_id,
            "transform": {
                "translation": {"x": x, "y": y, "z": z},
                "rotation": _rpy_to_quaternion(roll, pitch, yaw),
            },
        }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Thin Raspberry Pi client for a remote ROS 2 rosbridge_server.")
    parser.add_argument("--rosbridge-url", default=os.environ.get("ROSBRIDGE_URL", "ws://127.0.0.1:9090"))
    parser.add_argument("--reconnect-s", type=float, default=2.0)
    parser.add_argument("--connect-timeout-s", type=float, default=5.0)
    parser.add_argument("--loop-hz", type=float, default=100.0)

    parser.add_argument("--command-host", default="127.0.0.1")
    parser.add_argument("--command-port", type=int, default=5555)
    parser.add_argument("--observation-host", default="127.0.0.1")
    parser.add_argument("--observation-port", type=int, default=5556)
    parser.add_argument("--command-rate-hz", type=float, default=20.0)
    parser.add_argument("--command-timeout-s", type=float, default=0.5)
    parser.add_argument("--max-linear-x", type=float, default=0.30)
    parser.add_argument("--max-linear-y", type=float, default=0.30)
    parser.add_argument("--max-angular-z", type=float, default=1.57)

    parser.add_argument("--cmd-vel-topic", default="/xlerobot/cmd_vel")
    parser.add_argument("--odom-topic", default="/xlerobot/odom")
    parser.add_argument("--tf-topic", default="/tf")
    parser.add_argument("--tf-static-topic", default="/tf_static")
    parser.add_argument("--odom-frame-id", default="odom")
    parser.add_argument("--base-frame-id", default="base_link")
    parser.add_argument("--publish-tf", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--static-tf-rate-s", type=float, default=5.0)
    parser.add_argument("--observation-image-keys", default="front,wrist")
    parser.add_argument("--observation-image-topic-prefix", default="/xlerobot/camera")

    parser.add_argument("--enable-camera", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--camera-device", default="/dev/video0")
    parser.add_argument("--camera-topic", default="/xlerobot/camera/front/image/compressed")
    parser.add_argument("--camera-frame-id", default="front_camera")
    parser.add_argument("--camera-rate-hz", type=float, default=20.0)
    parser.add_argument("--camera-width", type=int, default=640)
    parser.add_argument("--camera-height", type=int, default=480)
    parser.add_argument("--camera-jpeg-quality", type=int, default=80)

    parser.add_argument("--enable-realsense", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--realsense-color-topic", default="/xlerobot/camera/front/image/compressed")
    parser.add_argument("--realsense-depth-topic", default="/xlerobot/camera/depth/image/compressed")
    parser.add_argument("--realsense-imu-topic", default="/xlerobot/imu/data")
    parser.add_argument("--realsense-color-frame-id", default="camera_color_optical_frame")
    parser.add_argument("--realsense-depth-frame-id", default="camera_depth_optical_frame")
    parser.add_argument("--realsense-imu-frame-id", default="camera_imu_optical_frame")
    parser.add_argument("--realsense-width", type=int, default=640)
    parser.add_argument("--realsense-height", type=int, default=480)
    parser.add_argument("--realsense-stream-fps", type=int, default=30)
    parser.add_argument("--realsense-color-rate-hz", type=float, default=20.0)
    parser.add_argument("--realsense-depth-rate-hz", type=float, default=10.0)
    parser.add_argument("--realsense-imu-rate-hz", type=float, default=100.0)
    parser.add_argument("--realsense-jpeg-quality", type=int, default=80)
    parser.add_argument("--realsense-enable-depth", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--realsense-enable-imu", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--realsense-align-depth-to-color", action=argparse.BooleanOptionalAction, default=True)

    parser.add_argument("--enable-lidar", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--lidar-port", default="/dev/ttyUSB0")
    parser.add_argument("--lidar-baudrate", type=int, default=460800)
    parser.add_argument("--lidar-angle-offset-deg", type=float, default=0.0)
    parser.add_argument("--lidar-frame-id", default="laser")
    parser.add_argument("--publish-lidar-tf", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--lidar-x", type=float, default=0.0)
    parser.add_argument("--lidar-y", type=float, default=0.0)
    parser.add_argument("--lidar-z", type=float, default=0.0)
    parser.add_argument("--lidar-roll", type=float, default=0.0)
    parser.add_argument("--lidar-pitch", type=float, default=0.0)
    parser.add_argument("--lidar-yaw", type=float, default=0.0)
    parser.add_argument("--scan-topic", default="/xlerobot/scan")
    parser.add_argument("--scan-rate-hz", type=float, default=10.0)
    parser.add_argument("--scan-bins", type=int, default=360)
    parser.add_argument("--lidar-range-min", type=float, default=0.15)
    parser.add_argument("--lidar-range-max", type=float, default=12.0)

    parser.add_argument("--log-level", default=os.environ.get("LOG_LEVEL", "INFO"))
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    logging.basicConfig(level=args.log_level.upper(), format="[%(levelname)s] %(message)s")
    bridge = PiRosbridgeBridge(args)
    try:
        bridge.spin()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.close()


if __name__ == "__main__":
    main()
