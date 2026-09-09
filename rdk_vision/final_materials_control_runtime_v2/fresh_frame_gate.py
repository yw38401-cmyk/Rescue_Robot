#!/usr/bin/env python3
"""Probe new camera frames or forward a bounded, fresh stereo burst."""

import argparse
from pathlib import Path
import time

from frame_policy import frame_is_fresh


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image

    parser = argparse.ArgumentParser()
    parser.add_argument("--input-topic", required=True)
    parser.add_argument("--output-topic")
    parser.add_argument("--epoch-file", required=True)
    parser.add_argument("--combined", action="store_true")
    parser.add_argument("--frames", type=int, default=3)
    parser.add_argument("--fps", type=float, default=5)
    parser.add_argument("--timeout", type=float, default=3)
    args = parser.parse_args()
    if args.frames < 1 or args.fps <= 0 or args.timeout <= 0:
        parser.error("frames/fps/timeout must be positive")
    if args.output_topic and not args.combined:
        parser.error("only combined stereo frames may be forwarded to StereoNet")
    epoch = float(Path(args.epoch_file).read_text(encoding="utf-8"))
    rclpy.init()

    class Gate(Node):
        def __init__(self):
            super().__init__("switching_camera_frame_gate")
            self.count = 0
            self.last_stamp = 0.0
            self.last_forward = None
            self.publisher = None
            if args.output_topic:
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.VOLATILE)
                self.publisher = self.create_publisher(Image, args.output_topic, qos)
            self.subscription = self.create_subscription(
                Image, args.input_topic, self.on_image, qos_profile_sensor_data)

        def on_image(self, message):
            if self.count >= args.frames:
                return
            if not frame_is_fresh(message, epoch, time.time(), args.combined, self.last_stamp):
                return
            if self.publisher is not None and self.publisher.get_subscription_count() < 1:
                return
            now = time.monotonic()
            if self.last_forward is not None and now - self.last_forward < 1 / args.fps:
                return
            if self.publisher is not None:
                self.publisher.publish(message)
            self.last_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            self.last_forward = now
            self.count += 1

    node = Gate()
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and node.count < args.frames and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        success = node.count == args.frames
        print(f"Fresh camera frames: {node.count}/{args.frames}", flush=True)
    finally:
        node.destroy_node()
        # timeout/SIGINT may already invalidate the default context.  Avoid a
        # second shutdown exception hiding the actual bounded timeout result.
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if success else 2


if __name__ == "__main__":
    raise SystemExit(main())
