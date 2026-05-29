#!/usr/bin/env python3
import argparse
import json
import logging
import math
import time

import numpy as np
import zmq

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode


BASE_MOTORS = {
    "base_left_wheel": Motor(7, "sts3215", MotorNormMode.RANGE_M100_100),
    "base_back_wheel": Motor(8, "sts3215", MotorNormMode.RANGE_M100_100),
    "base_right_wheel": Motor(9, "sts3215", MotorNormMode.RANGE_M100_100),
}


def degps_to_raw(degps: float) -> int:
    speed_int = int(round(degps * 4096.0 / 360.0))
    return max(-0x8000, min(0x7FFF, speed_int))


def raw_to_degps(raw_speed: int) -> float:
    return raw_speed / (4096.0 / 360.0)


def body_to_wheel_raw(
    x: float,
    y: float,
    theta_deg_s: float,
    wheel_radius: float = 0.05,
    base_radius: float = 0.125,
    max_raw: int = 3000,
) -> dict[str, int]:
    theta_rad_s = math.radians(theta_deg_s)
    velocity_vector = np.array([x, y, theta_rad_s])
    angles = np.radians(np.array([240, 0, 120]) - 90)
    matrix = np.array([[np.cos(angle), np.sin(angle), base_radius] for angle in angles])
    wheel_linear_speeds = matrix.dot(velocity_vector)
    wheel_deg_s = (wheel_linear_speeds / wheel_radius) * (180.0 / np.pi)

    raw_magnitudes = [abs(value) * 4096.0 / 360.0 for value in wheel_deg_s]
    max_computed = max(raw_magnitudes)
    if max_computed > max_raw:
        wheel_deg_s = wheel_deg_s * (max_raw / max_computed)

    wheel_raw = [degps_to_raw(value) for value in wheel_deg_s]
    return {
        "base_left_wheel": wheel_raw[0],
        "base_back_wheel": wheel_raw[1],
        "base_right_wheel": wheel_raw[2],
    }


def wheel_raw_to_body(
    left_wheel_speed: int,
    back_wheel_speed: int,
    right_wheel_speed: int,
    wheel_radius: float = 0.05,
    base_radius: float = 0.125,
) -> dict[str, float]:
    wheel_deg_s = np.array(
        [
            raw_to_degps(left_wheel_speed),
            raw_to_degps(back_wheel_speed),
            raw_to_degps(right_wheel_speed),
        ]
    )
    wheel_rad_s = wheel_deg_s * (np.pi / 180.0)
    wheel_linear_speeds = wheel_rad_s * wheel_radius
    angles = np.radians(np.array([240, 0, 120]) - 90)
    matrix = np.array([[np.cos(angle), np.sin(angle), base_radius] for angle in angles])
    x, y, theta_rad_s = np.linalg.inv(matrix).dot(wheel_linear_speeds)
    return {"x.vel": float(x), "y.vel": float(y), "theta.vel": float(math.degrees(theta_rad_s))}


class XLeRobotBaseHost:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.bus = FeetechMotorsBus(port=args.port, motors=BASE_MOTORS)
        self.context = zmq.Context()
        self.cmd_socket = self.context.socket(zmq.PULL)
        self.cmd_socket.setsockopt(zmq.CONFLATE, 1)
        self.cmd_socket.bind(f"tcp://*:{args.cmd_port}")
        self.obs_socket = self.context.socket(zmq.PUSH)
        self.obs_socket.setsockopt(zmq.CONFLATE, 1)
        self.obs_socket.bind(f"tcp://*:{args.obs_port}")
        self.last_cmd_time = time.monotonic()
        self.last_error_log_time = 0.0
        self.received_command = False
        self.watchdog_sent_stop = False

    def log_throttled_exception(self, message: str, interval_s: float = 2.0) -> None:
        now = time.monotonic()
        if now - self.last_error_log_time >= interval_s:
            logging.exception(message)
            self.last_error_log_time = now

    def connect(self) -> None:
        self.bus.connect()
        self.bus.disable_torque()
        self.bus.configure_motors()
        for motor in BASE_MOTORS:
            self.bus.write("Operating_Mode", motor, OperatingMode.VELOCITY.value)
        self.bus.enable_torque()
        self.stop_base()
        logging.info("xLeRobot base host connected on %s", self.args.port)

    def stop_base(self) -> None:
        self.bus.sync_write("Goal_Velocity", dict.fromkeys(BASE_MOTORS, 0), num_retry=5)

    def send_body_velocity(self, action: dict[str, float]) -> None:
        x = float(action.get("x.vel", 0.0))
        y = float(action.get("y.vel", 0.0))
        theta = float(action.get("theta.vel", 0.0))
        wheel_goal = body_to_wheel_raw(x, y, theta, max_raw=self.args.max_raw)
        self.bus.sync_write("Goal_Velocity", wheel_goal)

    def publish_observation(self) -> None:
        try:
            wheel_vel = self.bus.sync_read("Present_Velocity", list(BASE_MOTORS))
        except Exception:
            self.log_throttled_exception("Failed to read wheel velocities")
            return
        obs = wheel_raw_to_body(
            wheel_vel["base_left_wheel"],
            wheel_vel["base_back_wheel"],
            wheel_vel["base_right_wheel"],
        )
        obs.update({f"{name}.raw_vel": int(value) for name, value in wheel_vel.items()})
        try:
            self.obs_socket.send_string(json.dumps(obs), flags=zmq.NOBLOCK)
        except zmq.Again:
            pass

    def spin(self) -> None:
        poller = zmq.Poller()
        poller.register(self.cmd_socket, zmq.POLLIN)
        period = 1.0 / max(self.args.loop_hz, 1.0)
        obs_period = 1.0 / self.args.obs_rate_hz if self.args.obs_rate_hz > 0.0 else None
        next_obs_time = 0.0
        deadline = time.monotonic() + self.args.run_seconds

        while time.monotonic() < deadline:
            started = time.monotonic()
            now = started
            events = dict(poller.poll(0))
            if self.cmd_socket in events:
                try:
                    action = json.loads(self.cmd_socket.recv_string(zmq.NOBLOCK))
                    self.send_body_velocity(action)
                    self.last_cmd_time = time.monotonic()
                    self.received_command = True
                    self.watchdog_sent_stop = False
                except Exception:
                    logging.exception("Failed to process command")

            if (
                self.received_command
                and not self.watchdog_sent_stop
                and time.monotonic() - self.last_cmd_time > self.args.watchdog_s
            ):
                try:
                    self.stop_base()
                except Exception:
                    self.log_throttled_exception("Failed to stop base in watchdog")
                self.last_cmd_time = time.monotonic()
                self.watchdog_sent_stop = True

            if obs_period is not None and now >= next_obs_time:
                self.publish_observation()
                next_obs_time = now + obs_period
            elapsed = time.monotonic() - started
            time.sleep(max(0.0, period - elapsed))

    def close(self) -> None:
        try:
            try:
                self.stop_base()
            except Exception:
                logging.exception("Failed to stop base during shutdown")
        finally:
            try:
                self.bus.disconnect(disable_torque=True)
            except Exception:
                logging.exception("Failed to disconnect Feetech bus cleanly")
            self.cmd_socket.close(0)
            self.obs_socket.close(0)
            self.context.term()


def main() -> None:
    parser = argparse.ArgumentParser(description="Base-only xLeRobot host for wheel motors 7, 8, 9.")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--cmd-port", type=int, default=5555)
    parser.add_argument("--obs-port", type=int, default=5556)
    parser.add_argument("--run-seconds", type=float, default=86400.0)
    parser.add_argument("--loop-hz", type=float, default=20.0)
    parser.add_argument("--obs-rate-hz", type=float, default=20.0)
    parser.add_argument("--watchdog-s", type=float, default=0.5)
    parser.add_argument("--max-raw", type=int, default=3000)
    parser.add_argument("--log-level", default="INFO")
    args = parser.parse_args()

    logging.basicConfig(level=args.log_level.upper(), format="[%(levelname)s] %(message)s")
    host = XLeRobotBaseHost(args)
    try:
        host.connect()
        host.spin()
    except KeyboardInterrupt:
        pass
    finally:
        host.close()


if __name__ == "__main__":
    main()
