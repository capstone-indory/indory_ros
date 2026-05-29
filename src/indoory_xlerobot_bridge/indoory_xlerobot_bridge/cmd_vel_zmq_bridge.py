#!/usr/bin/env python3
import base64
import json
import math
import time
from typing import Any

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from tf2_ros import TransformBroadcaster
import zmq


def _clip(value: float, limit: float) -> float:
    if limit <= 0.0:
        return value
    return max(-limit, min(limit, value))


def _yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


class CmdVelZmqBridge(Node):
    def __init__(self) -> None:
        super().__init__("xlerobot_cmd_vel_zmq_bridge")

        self.declare_parameter("remote_ip", "127.0.0.1")
        self.declare_parameter("command_port", 5555)
        self.declare_parameter("observation_port", 5556)
        self.declare_parameter("cmd_vel_topic", "/xlerobot/cmd_vel")
        self.declare_parameter("odom_topic", "/xlerobot/odom")
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("publish_images", True)
        self.declare_parameter("camera_keys", ["front", "wrist"])
        self.declare_parameter("command_rate_hz", 20.0)
        self.declare_parameter("observation_rate_hz", 30.0)
        self.declare_parameter("command_timeout_s", 0.5)
        self.declare_parameter("max_linear_x", 0.30)
        self.declare_parameter("max_linear_y", 0.30)
        self.declare_parameter("max_angular_z", 1.57)

        self.remote_ip = self.get_parameter("remote_ip").value
        self.command_port = int(self.get_parameter("command_port").value)
        self.observation_port = int(self.get_parameter("observation_port").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        self.odom_frame_id = str(self.get_parameter("odom_frame_id").value)
        self.base_frame_id = str(self.get_parameter("base_frame_id").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.publish_images = bool(self.get_parameter("publish_images").value)
        self.camera_keys = list(self.get_parameter("camera_keys").value)
        self.command_timeout_s = float(self.get_parameter("command_timeout_s").value)
        self.max_linear_x = float(self.get_parameter("max_linear_x").value)
        self.max_linear_y = float(self.get_parameter("max_linear_y").value)
        self.max_angular_z = float(self.get_parameter("max_angular_z").value)

        self.context = zmq.Context()
        self.cmd_socket = self.context.socket(zmq.PUSH)
        self.cmd_socket.setsockopt(zmq.CONFLATE, 1)
        self.cmd_socket.connect(f"tcp://{self.remote_ip}:{self.command_port}")

        self.obs_socket = self.context.socket(zmq.PULL)
        self.obs_socket.setsockopt(zmq.CONFLATE, 1)
        self.obs_socket.connect(f"tcp://{self.remote_ip}:{self.observation_port}")

        self.latest_twist = Twist()
        self.latest_cmd_time = 0.0
        self.last_sent_action: dict[str, float] | None = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_odom_time = time.monotonic()

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.image_pubs = {
            key: self.create_publisher(CompressedImage, f"/camera/{key}/image/compressed", 10)
            for key in self.camera_keys
        }

        self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, 10)

        command_rate_hz = max(1.0, float(self.get_parameter("command_rate_hz").value))
        observation_rate_hz = max(1.0, float(self.get_parameter("observation_rate_hz").value))
        self.create_timer(1.0 / command_rate_hz, self._send_latest_command)
        self.create_timer(1.0 / observation_rate_hz, self._poll_observation)

        self.get_logger().info(
            f"Bridging {cmd_vel_topic} to tcp://{self.remote_ip}:{self.command_port}; "
            f"observations from tcp://{self.remote_ip}:{self.observation_port}"
        )

    def destroy_node(self) -> bool:
        self._send_action({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
        self.cmd_socket.close(0)
        self.obs_socket.close(0)
        self.context.term()
        return super().destroy_node()

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.latest_twist = msg
        self.latest_cmd_time = time.monotonic()

    def _send_latest_command(self) -> None:
        now = time.monotonic()
        if now - self.latest_cmd_time > self.command_timeout_s:
            action = {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}
        else:
            action = {
                "x.vel": _clip(float(self.latest_twist.linear.x), self.max_linear_x),
                "y.vel": _clip(float(self.latest_twist.linear.y), self.max_linear_y),
                "theta.vel": math.degrees(_clip(float(self.latest_twist.angular.z), self.max_angular_z)),
            }

        action_is_nonzero = any(abs(value) > 1e-9 for value in action.values())
        if action != self.last_sent_action or action_is_nonzero:
            self._send_action(action)
            self.last_sent_action = action

    def _send_action(self, action: dict[str, float]) -> None:
        try:
            self.cmd_socket.send_string(json.dumps(action), flags=zmq.NOBLOCK)
        except zmq.Again:
            self.get_logger().warning("Command socket is busy; dropping latest cmd_vel action.")
        except zmq.ZMQError as exc:
            self.get_logger().error(f"Failed to send ZMQ command: {exc}")

    def _poll_observation(self) -> None:
        latest_msg = None
        while True:
            try:
                latest_msg = self.obs_socket.recv_string(flags=zmq.NOBLOCK)
            except zmq.Again:
                break
            except zmq.ZMQError as exc:
                self.get_logger().error(f"Failed to receive ZMQ observation: {exc}")
                return

        if latest_msg is None:
            return

        try:
            observation = json.loads(latest_msg)
        except json.JSONDecodeError as exc:
            self.get_logger().warning(f"Dropping invalid observation JSON: {exc}")
            return

        self._publish_odom(observation)
        if self.publish_images:
            self._publish_images(observation)

    def _publish_odom(self, observation: dict[str, Any]) -> None:
        now = time.monotonic()
        dt = max(0.0, now - self.last_odom_time)
        self.last_odom_time = now

        vx = float(observation.get("x.vel", 0.0))
        vy = float(observation.get("y.vel", 0.0))
        wz = math.radians(float(observation.get("theta.vel", 0.0)))

        self.yaw += wz * dt
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        self.x += (vx * cos_yaw - vy * sin_yaw) * dt
        self.y += (vx * sin_yaw + vy * cos_yaw) * dt

        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = _yaw_to_quaternion(self.yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.odom_frame_id
            transform.child_frame_id = self.base_frame_id
            transform.transform.translation.x = self.x
            transform.transform.translation.y = self.y
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(transform)

    def _publish_images(self, observation: dict[str, Any]) -> None:
        stamp = self.get_clock().now().to_msg()
        for key, publisher in self.image_pubs.items():
            encoded = observation.get(key)
            if not encoded:
                continue
            try:
                image = CompressedImage()
                image.header.stamp = stamp
                image.header.frame_id = f"{key}_camera"
                image.format = "jpeg"
                image.data = base64.b64decode(encoded)
                publisher.publish(image)
            except (TypeError, ValueError) as exc:
                self.get_logger().warning(f"Dropping invalid {key} image payload: {exc}")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CmdVelZmqBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
