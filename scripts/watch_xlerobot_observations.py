#!/usr/bin/env python3
import argparse
import json
import time

import zmq


def main() -> None:
    parser = argparse.ArgumentParser(description="Watch LeKiwi/xLeRobot ZMQ observations.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5556)
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--count", type=int, default=5)
    args = parser.parse_args()

    context = zmq.Context()
    socket = context.socket(zmq.PULL)
    socket.setsockopt(zmq.CONFLATE, 1)
    socket.connect(f"tcp://{args.host}:{args.port}")

    poller = zmq.Poller()
    poller.register(socket, zmq.POLLIN)

    seen = 0
    deadline = time.monotonic() + args.timeout
    try:
        while seen < args.count and time.monotonic() < deadline:
            remaining_ms = max(1, int((deadline - time.monotonic()) * 1000))
            events = dict(poller.poll(remaining_ms))
            if socket not in events:
                break
            data = json.loads(socket.recv_string())
            scalar_keys = [
                "arm_shoulder_pan.pos",
                "arm_shoulder_lift.pos",
                "arm_elbow_flex.pos",
                "arm_wrist_flex.pos",
                "arm_wrist_roll.pos",
                "arm_gripper.pos",
                "x.vel",
                "y.vel",
                "theta.vel",
            ]
            summary = {key: data.get(key) for key in scalar_keys if key in data}
            image_keys = {key: f"{len(value)} chars" for key, value in data.items() if isinstance(value, str)}
            print(json.dumps({"state": summary, "images": image_keys}, indent=2))
            seen += 1
    finally:
        socket.close(0)
        context.term()

    if seen == 0:
        raise SystemExit("No observations received. Is start_xlerobot_host.sh running?")


if __name__ == "__main__":
    main()
