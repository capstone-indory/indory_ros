#!/usr/bin/env python3
"""Pi-side compatibility gateway for indory_isaac_sim ZMQ clients.

This process keeps the existing Pi rosbridge I/O path intact:

  Pi hardware -> rosbridge /xlerobot/scan,/xlerobot/odom
  rosbridge /xlerobot/cmd_vel -> Pi hardware

It adds an indory_isaac_sim-shaped ZMQ endpoint next to it:

  PUB  scan.<robot_id>, proprio.<robot_id>   -> ZMQ clients
  PULL base_cmd_vel commands                 <- ZMQ clients
  REP  fleet_info/topic_list/health          <-> ZMQ clients

The defaults follow indory_isaac_sim's homeserver_udp profile (8855/8856/8857)
so they do not collide with the Pi base host's local 5555/5556 ZMQ ports.
"""

from __future__ import annotations

import argparse
import array
import logging
import math
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any

import msgpack
import zmq

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from pi_rosbridge_client import SimpleWebSocket, WebSocketClosed  # noqa: E402

SCHEMA_VERSION = "xlerobot_v1"
SCHEMA_VERSION_V11 = "xlerobot_v1.1"
JOINT_POS_ORDER = [
    "Rotation",
    "Pitch",
    "Elbow",
    "Wrist_Pitch",
    "Wrist_Roll",
    "Jaw",
    "Rotation_2",
    "Pitch_2",
    "Elbow_2",
    "Wrist_Pitch_2",
    "Wrist_Roll_2",
    "Jaw_2",
    "head_pan_joint",
    "head_tilt_joint",
]
JOINT_VEL_ORDER = [
    "root_x_axis_joint",
    "root_y_axis_joint",
    "root_z_rotation_joint",
]


def _stamp_ns_from_header(msg: dict[str, Any]) -> int:
    header = msg.get("header") if isinstance(msg, dict) else None
    stamp = header.get("stamp") if isinstance(header, dict) else None
    if isinstance(stamp, dict):
        try:
            sec = int(stamp.get("sec", 0))
            nanosec = int(stamp.get("nanosec", 0))
            if sec or nanosec:
                return sec * 1_000_000_000 + nanosec
        except (TypeError, ValueError):
            pass
    return time.time_ns()


def _frame_id(msg: dict[str, Any], fallback: str) -> str:
    header = msg.get("header") if isinstance(msg, dict) else None
    if isinstance(header, dict):
        frame = header.get("frame_id")
        if isinstance(frame, str) and frame:
            return frame
    return fallback


def _float(value: Any, default: float = 0.0) -> float:
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(parsed):
        return default
    return parsed


def _float_list(values: Any, width: int, default: float = 0.0) -> list[float]:
    if not isinstance(values, list):
        return [default] * width
    out = [_float(v, default) for v in values[:width]]
    if len(out) < width:
        out.extend([default] * (width - len(out)))
    return out


def _quat_yaw(q: dict[str, Any]) -> float:
    x = _float(q.get("x"))
    y = _float(q.get("y"))
    z = _float(q.get("z"))
    w = _float(q.get("w"), 1.0)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _scan_payload(ros_msg: dict[str, Any], robot_id: int, fallback_frame: str) -> tuple[str, dict[str, Any]]:
    topic = f"scan.{robot_id}"
    raw_ranges = ros_msg.get("ranges") or []
    ranges = array.array("f")
    for raw in raw_ranges:
        value = _float(raw, math.inf)
        ranges.append(value)
    num_ranges = len(ranges)
    angle_min = _float(ros_msg.get("angle_min"), -math.pi)
    angle_increment = _float(ros_msg.get("angle_increment"), 0.0)
    if angle_increment == 0.0 and num_ranges > 1:
        angle_max_raw = _float(ros_msg.get("angle_max"), math.pi)
        angle_increment = (angle_max_raw - angle_min) / float(num_ranges - 1)
    angle_max = _float(
        ros_msg.get("angle_max"),
        angle_min + max(0, num_ranges - 1) * angle_increment,
    )
    payload = {
        "schema": SCHEMA_VERSION,
        "stamp_ns": _stamp_ns_from_header(ros_msg),
        "topic": topic,
        "frame": _frame_id(ros_msg, fallback_frame),
        "encoding": "f32",
        "ranges": ranges.tobytes(),
        "num_ranges": num_ranges,
        "angle_min": angle_min,
        "angle_max": angle_max,
        "angle_increment": angle_increment,
        "range_min": _float(ros_msg.get("range_min"), 0.05),
        "range_max": _float(ros_msg.get("range_max"), 12.0),
    }
    return topic, payload


def _proprio_payload(ros_msg: dict[str, Any], robot_id: int, fallback_frame: str) -> tuple[str, dict[str, Any]]:
    topic = f"proprio.{robot_id}"
    pose_msg = ((ros_msg.get("pose") or {}).get("pose") or {})
    twist_msg = ((ros_msg.get("twist") or {}).get("twist") or {})
    position = pose_msg.get("position") or {}
    orientation = pose_msg.get("orientation") or {}
    linear = twist_msg.get("linear") or {}
    angular = twist_msg.get("angular") or {}
    yaw = _quat_yaw(orientation)
    payload = {
        "schema": SCHEMA_VERSION,
        "stamp_ns": _stamp_ns_from_header(ros_msg),
        "topic": topic,
        "frame": f"proprio_{robot_id}",
        "robot_id": robot_id,
        "joint_names_pos": JOINT_POS_ORDER,
        "joint_pos": [0.0] * len(JOINT_POS_ORDER),
        "joint_vel": [0.0] * len(JOINT_POS_ORDER),
        "gripper_state": {"right": 0.0, "left": 0.0},
        "gripper_velocity": {"right": 0.0, "left": 0.0},
        "joint_vel_arm_sample": [
            _float(position.get("x")),
            _float(position.get("y")),
            yaw,
        ],
        "joint_names_base": JOINT_VEL_ORDER,
        "base_joint_vel": [
            _float(linear.get("x")),
            _float(linear.get("y")),
            _float(angular.get("z")),
        ],
        "base_pose": [
            _float(position.get("x")),
            _float(position.get("y")),
            _float(position.get("z")),
            _float(orientation.get("x")),
            _float(orientation.get("y")),
            _float(orientation.get("z")),
            _float(orientation.get("w"), 1.0),
        ],
        "base_twist": [
            _float(linear.get("x")),
            _float(linear.get("y")),
            _float(linear.get("z")),
            _float(angular.get("x")),
            _float(angular.get("y")),
            _float(angular.get("z")),
        ],
        "base_forward_w": [math.cos(yaw), math.sin(yaw), 0.0],
        "base_motion_model": "pi_rosbridge_hardware",
        "base_state_source": _frame_id(ros_msg, fallback_frame),
        "base_command_frame": "body",
        "base_command_age_ms": None,
        "base_cmd_vel_applied": None,
        "base_recenter_count": 0,
    }
    return topic, payload


class IsaacCompatGateway:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.stop_event = threading.Event()
        self.context = zmq.Context.instance()
        self.ws: SimpleWebSocket | None = None
        self.ws_lock = threading.Lock()
        self.last_scan_ns: int | None = None
        self.last_proprio_ns: int | None = None
        self.last_command_ns: int | None = None

        self.pub_socket = self.context.socket(zmq.PUB)
        self.pub_socket.setsockopt(zmq.LINGER, 0)
        self.pub_socket.setsockopt(zmq.SNDHWM, int(args.pub_hwm))
        self.pub_socket.bind(f"tcp://{args.bind_host}:{args.pub_port}")

        self.pull_socket = self.context.socket(zmq.PULL)
        self.pull_socket.setsockopt(zmq.LINGER, 0)
        self.pull_socket.setsockopt(zmq.RCVHWM, int(args.pull_hwm))
        self.pull_socket.bind(f"tcp://{args.bind_host}:{args.pull_port}")

        self.rep_socket = self.context.socket(zmq.REP)
        self.rep_socket.setsockopt(zmq.LINGER, 0)
        self.rep_socket.bind(f"tcp://{args.bind_host}:{args.rep_port}")

    def run(self) -> None:
        logging.info(
            "indory_isaac_sim compat gateway: PUB tcp://%s:%s, PULL tcp://%s:%s, REP tcp://%s:%s",
            self.args.bind_host,
            self.args.pub_port,
            self.args.bind_host,
            self.args.pull_port,
            self.args.bind_host,
            self.args.rep_port,
        )
        threads = [
            threading.Thread(target=self._command_loop, name="zmq-command", daemon=True),
            threading.Thread(target=self._rpc_loop, name="zmq-rpc", daemon=True),
        ]
        for thread in threads:
            thread.start()
        self._rosbridge_loop()

    def close(self) -> None:
        self.stop_event.set()
        with self.ws_lock:
            if self.ws is not None:
                self.ws.close()
                self.ws = None
        for socket_obj in (self.pub_socket, self.pull_socket, self.rep_socket):
            socket_obj.close(0)

    def _rosbridge_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                ws = SimpleWebSocket(
                    self.args.rosbridge_url,
                    connect_timeout=self.args.connect_timeout_s,
                    read_timeout=self.args.read_timeout_s,
                )
                ws.connect()
                with self.ws_lock:
                    self.ws = ws
                    self._setup_rosbridge_locked()
                logging.info("Connected to rosbridge at %s", self.args.rosbridge_url)
                self._connected_rosbridge_loop()
            except (OSError, WebSocketClosed, RuntimeError, ValueError) as exc:
                logging.warning("rosbridge connection lost: %s", exc)
            finally:
                with self.ws_lock:
                    if self.ws is not None:
                        self.ws.close()
                    self.ws = None
            self.stop_event.wait(self.args.reconnect_s)

    def _setup_rosbridge_locked(self) -> None:
        assert self.ws is not None
        self.ws.send_json(
            {"op": "subscribe", "topic": self.args.scan_topic, "type": "sensor_msgs/LaserScan"}
        )
        self.ws.send_json(
            {"op": "subscribe", "topic": self.args.odom_topic, "type": "nav_msgs/Odometry"}
        )
        self.ws.send_json(
            {"op": "advertise", "topic": self.args.cmd_vel_topic, "type": "geometry_msgs/Twist"}
        )
        self.ws.send_json(
            {
                "op": "advertise",
                "topic": self.args.joint_target_topic,
                "type": "std_msgs/Float64MultiArray",
            }
        )

    def _connected_rosbridge_loop(self) -> None:
        while not self.stop_event.is_set():
            with self.ws_lock:
                ws = self.ws
                envelope = ws.recv_json(timeout=0.1) if ws is not None else None
            if envelope is None:
                continue
            if envelope.get("op") != "publish":
                continue
            topic = envelope.get("topic")
            msg = envelope.get("msg")
            if not isinstance(msg, dict):
                continue
            if topic == self.args.scan_topic:
                zmq_topic, payload = _scan_payload(msg, self.args.robot_id, self.args.scan_frame)
                self._publish_zmq(zmq_topic, payload)
                self.last_scan_ns = time.time_ns()
            elif topic == self.args.odom_topic:
                zmq_topic, payload = _proprio_payload(msg, self.args.robot_id, self.args.base_frame)
                self._publish_zmq(zmq_topic, payload)
                self.last_proprio_ns = time.time_ns()

    def _publish_zmq(self, topic: str, payload: dict[str, Any]) -> None:
        packed = msgpack.packb(payload, use_bin_type=True)
        try:
            self.pub_socket.send_multipart([topic.encode("ascii"), packed], flags=zmq.NOBLOCK)
        except zmq.Again:
            logging.debug("ZMQ PUB queue full; dropped %s", topic)

    def _command_loop(self) -> None:
        poller = zmq.Poller()
        poller.register(self.pull_socket, zmq.POLLIN)
        while not self.stop_event.is_set():
            try:
                events = dict(poller.poll(100))
            except zmq.ZMQError:
                if self.stop_event.is_set():
                    return
                raise
            if self.pull_socket not in events:
                continue
            try:
                raw = self.pull_socket.recv(flags=zmq.NOBLOCK)
                command = msgpack.unpackb(raw, raw=False)
            except (zmq.Again, msgpack.ExtraData, ValueError) as exc:
                logging.warning("Could not decode ZMQ command: %s", exc)
                continue
            if not isinstance(command, dict):
                continue
            if int(command.get("robot_id", 0)) != self.args.robot_id:
                continue
            self._forward_command(command)

    def _forward_command(self, command: dict[str, Any]) -> None:
        base = command.get("base_cmd_vel")
        if isinstance(base, list) and len(base) >= 3:
            vx, vy, wz = _float_list(base, 3)
            twist = {
                "linear": {"x": vx, "y": vy, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": wz},
            }
            self._rosbridge_publish(self.args.cmd_vel_topic, twist)
            self.last_command_ns = time.time_ns()

        joints = command.get("arm_joint_pos_target")
        if isinstance(joints, list) and joints:
            self._rosbridge_publish(
                self.args.joint_target_topic,
                {"data": _float_list(joints, len(JOINT_POS_ORDER))},
            )

    def _rosbridge_publish(self, topic: str, msg: dict[str, Any]) -> None:
        with self.ws_lock:
            if self.ws is None:
                return
            self.ws.send_json({"op": "publish", "topic": topic, "msg": msg})

    def _rpc_loop(self) -> None:
        poller = zmq.Poller()
        poller.register(self.rep_socket, zmq.POLLIN)
        while not self.stop_event.is_set():
            try:
                events = dict(poller.poll(100))
            except zmq.ZMQError:
                if self.stop_event.is_set():
                    return
                raise
            if self.rep_socket not in events:
                continue
            try:
                raw = self.rep_socket.recv(flags=zmq.NOBLOCK)
                request = msgpack.unpackb(raw, raw=False)
                reply = self._rpc_reply(request)
            except Exception as exc:  # keep REP socket synchronized
                reply = self._pack_rpc_reply(False, error=str(exc))
            self.rep_socket.send(reply)

    def _rpc_reply(self, request: Any) -> bytes:
        if not isinstance(request, dict):
            return self._pack_rpc_reply(False, error="rpc request must be a dict")
        if request.get("schema") not in (SCHEMA_VERSION, SCHEMA_VERSION_V11):
            return self._pack_rpc_reply(False, error=f"unsupported schema {request.get('schema')!r}")
        op = request.get("op")
        if op == "topic_list":
            return self._pack_rpc_reply(True, topics=self._topics())
        if op == "fleet_info":
            return self._pack_rpc_reply(
                True,
                num_robots=self.args.num_robots,
                vr_mode=True,
                command_schema=SCHEMA_VERSION_V11,
                ik_config=None,
                base_model={"source": "indory_ros_pi_compat_gateway"},
                action_dim_per_robot=23,
                action_dim=23 * int(self.args.num_robots),
            )
        if op == "joint_names":
            return self._pack_rpc_reply(
                True,
                joint_pos_order=JOINT_POS_ORDER,
                joint_vel_order=JOINT_VEL_ORDER,
            )
        if op == "health":
            now = time.time_ns()
            return self._pack_rpc_reply(
                True,
                health={
                    "ok": True,
                    "source": "indory_ros_pi_compat_gateway",
                    "rosbridge_url": self.args.rosbridge_url,
                    "scan_age_ms": self._age_ms(now, self.last_scan_ns),
                    "proprio_age_ms": self._age_ms(now, self.last_proprio_ns),
                    "command_age_ms": self._age_ms(now, self.last_command_ns),
                },
            )
        if op == "stream_stats":
            return self._pack_rpc_reply(
                True,
                stats={topic: {"enabled": True} for topic in self._topics()},
            )
        if op in ("enable_stream", "disable_stream", "set_stream_rate", "set_stream_param", "reset"):
            return self._pack_rpc_reply(True)
        if op == "set_pose":
            return self._pack_rpc_reply(False, error="set_pose is not supported by the Pi hardware gateway")
        if op == "shutdown":
            return self._pack_rpc_reply(False, error="shutdown is disabled on the Pi hardware gateway")
        return self._pack_rpc_reply(False, error=f"unsupported op {op!r}")

    def _topics(self) -> list[str]:
        rid = int(self.args.robot_id)
        return [f"scan.{rid}", f"proprio.{rid}"]

    @staticmethod
    def _age_ms(now_ns: int, stamp_ns: int | None) -> float | None:
        if stamp_ns is None:
            return None
        return (now_ns - stamp_ns) / 1_000_000.0

    @staticmethod
    def _pack_rpc_reply(ok: bool, *, error: str | None = None, **payload: Any) -> bytes:
        body: dict[str, Any] = {"schema": SCHEMA_VERSION, "ok": bool(ok)}
        if error is not None:
            body["error"] = str(error)
        body.update(payload)
        return msgpack.packb(body, use_bin_type=True)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Bridge Pi rosbridge scan/odom/cmd_vel to indory_isaac_sim ZMQ clients."
    )
    parser.add_argument("--rosbridge-url", default="ws://127.0.0.1:9090")
    parser.add_argument("--reconnect-s", type=float, default=2.0)
    parser.add_argument("--connect-timeout-s", type=float, default=5.0)
    parser.add_argument("--read-timeout-s", type=float, default=5.0)
    parser.add_argument("--bind-host", default="0.0.0.0")
    parser.add_argument("--pub-port", type=int, default=8855)
    parser.add_argument("--pull-port", type=int, default=8856)
    parser.add_argument("--rep-port", type=int, default=8857)
    parser.add_argument("--pub-hwm", type=int, default=16)
    parser.add_argument("--pull-hwm", type=int, default=8)
    parser.add_argument("--robot-id", type=int, default=0)
    parser.add_argument("--num-robots", type=int, default=1)
    parser.add_argument("--scan-topic", default="/xlerobot/scan")
    parser.add_argument("--odom-topic", default="/xlerobot/odom")
    parser.add_argument("--cmd-vel-topic", default="/xlerobot/cmd_vel")
    parser.add_argument("--joint-target-topic", default="/xlerobot/teleop/joint_targets")
    parser.add_argument("--scan-frame", default="laser")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--log-level", default="INFO")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    logging.basicConfig(
        level=getattr(logging, str(args.log_level).upper(), logging.INFO),
        format="%(asctime)s %(levelname)s %(message)s",
    )
    gateway = IsaacCompatGateway(args)

    def _stop(_signum: int, _frame: Any) -> None:
        gateway.close()

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    try:
        gateway.run()
    finally:
        gateway.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
