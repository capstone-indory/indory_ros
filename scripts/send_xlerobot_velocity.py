#!/usr/bin/env python3
import argparse
import json
import time

import zmq


def main() -> None:
    parser = argparse.ArgumentParser(description="Send a direct LeKiwi/xLeRobot base velocity command.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--x", type=float, default=0.0, help="Forward velocity in m/s.")
    parser.add_argument("--y", type=float, default=0.0, help="Left velocity in m/s.")
    parser.add_argument("--theta", type=float, default=0.0, help="Yaw velocity in deg/s.")
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds to repeat before sending stop.")
    parser.add_argument("--rate", type=float, default=20.0)
    args = parser.parse_args()

    context = zmq.Context()
    socket = context.socket(zmq.PUSH)
    socket.setsockopt(zmq.CONFLATE, 1)
    socket.connect(f"tcp://{args.host}:{args.port}")

    action = {"x.vel": args.x, "y.vel": args.y, "theta.vel": args.theta}
    stop = {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}

    try:
        if args.duration <= 0.0:
            socket.send_string(json.dumps(action))
            return

        period = 1.0 / max(args.rate, 1.0)
        deadline = time.monotonic() + args.duration
        while time.monotonic() < deadline:
            socket.send_string(json.dumps(action))
            time.sleep(period)
    finally:
        socket.send_string(json.dumps(stop))
        socket.close(0)
        context.term()


if __name__ == "__main__":
    main()
