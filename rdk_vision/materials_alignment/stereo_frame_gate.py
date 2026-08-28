#!/usr/bin/env python3
"""Forward a small, rate-limited burst of stereo frames to StereoNet."""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Image


class StereoFrameGate(Node):
    def __init__(self, args):
        super().__init__("stereo_frame_gate")
        self.args = args
        self.forwarded = 0
        self.last_forward_time = 0.0
        # Camera input is consumed as sensor data so a reliable or best-effort
        # MIPI publisher is accepted.  StereoNet commonly subscribes reliably,
        # therefore the gated output itself must be reliable.
        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.publisher = self.create_publisher(Image, args.output_topic, output_qos)
        self.subscription = self.create_subscription(
            Image, args.input_topic, self.on_image, qos_profile_sensor_data
        )

    def on_image(self, message):
        if self.forwarded >= self.args.frames:
            return
        if self.publisher.get_subscription_count() < 1:
            return
        now = time.monotonic()
        interval = 1.0 / self.args.fps
        if self.last_forward_time and now - self.last_forward_time < interval:
            return
        self.publisher.publish(message)
        self.last_forward_time = now
        self.forwarded += 1
        self.get_logger().info(
            f"Forwarded stereo frame {self.forwarded}/{self.args.frames}"
        )


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-topic", default="/image_combine_raw")
    parser.add_argument("--output-topic", default="/stereo_trigger_input")
    parser.add_argument("--frames", type=int, default=6)
    parser.add_argument("--fps", type=float, default=5.0)
    parser.add_argument("--timeout", type=float, default=10.0)
    return parser.parse_args()


def main():
    args = parse_args()
    if args.frames < 1 or args.fps <= 0.0 or args.timeout <= 0.0:
        raise ValueError("frames, fps and timeout must be positive")
    rclpy.init()
    node = StereoFrameGate(args)
    deadline = time.monotonic() + args.timeout
    try:
        while (
            rclpy.ok()
            and node.forwarded < args.frames
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        forwarded = node.forwarded
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if forwarded < args.frames:
        print(
            f"Stereo gate timed out after forwarding {forwarded}/{args.frames} frames",
            file=sys.stderr,
        )
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
