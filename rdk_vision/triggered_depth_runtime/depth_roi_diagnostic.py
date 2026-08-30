#!/usr/bin/env python3
"""Print read-only StereoNet depth statistics for one displayed target box."""

import argparse
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def decode_depth_metres(message):
    encoding = message.encoding.lower()
    if encoding in ("16uc1", "mono16", "16sc1"):
        depth = np.frombuffer(message.data, dtype=np.uint16).reshape(
            message.height, message.step // 2
        )[:, : message.width]
        return depth.astype(np.float32) * 0.001
    if encoding in ("32fc1", "32fc"):
        depth = np.frombuffer(message.data, dtype=np.float32).reshape(
            message.height, message.step // 4
        )[:, : message.width].copy()
        finite = depth[np.isfinite(depth) & (depth > 0)]
        if finite.size and float(np.median(finite)) > 20.0:
            depth *= 0.001
        return depth
    raise ValueError(f"unsupported depth encoding: {message.encoding}")


def summarize(values, minimum, maximum):
    finite = values[np.isfinite(values)]
    valid = finite[(finite >= minimum) & (finite <= maximum)]
    result = {
        "pixels": int(values.size),
        "finite": int(finite.size),
        "valid": int(valid.size),
    }
    if valid.size:
        result.update(
            {
                "min_m": float(np.min(valid)),
                "median_m": float(np.median(valid)),
                "max_m": float(np.max(valid)),
            }
        )
    return result


class DepthProbe(Node):
    def __init__(self, args):
        super().__init__("depth_roi_diagnostic")
        self.args = args
        self.result = None
        self.create_subscription(
            Image,
            args.topic,
            self.on_depth,
            qos_profile_sensor_data,
        )

    def on_depth(self, message):
        depth = decode_depth_metres(message)
        depth_height, depth_width = depth.shape
        x1, y1, x2, y2 = self.args.box
        dx1 = int(np.clip(math.floor(x1 * depth_width / self.args.frame_width), 0, depth_width - 1))
        dx2 = int(np.clip(math.ceil(x2 * depth_width / self.args.frame_width), dx1 + 1, depth_width))
        dy1 = int(np.clip(math.floor(y1 * depth_height / self.args.frame_height), 0, depth_height - 1))
        dy2 = int(np.clip(math.ceil(y2 * depth_height / self.args.frame_height), dy1 + 1, depth_height))
        if self.args.rotate_180:
            dx1, dx2 = depth_width - dx2, depth_width - dx1
            dy1, dy2 = depth_height - dy2, depth_height - dy1
        margin_x = int((dx2 - dx1) * self.args.margin)
        margin_y = int((dy2 - dy1) * self.args.margin)
        inner_x1, inner_x2 = dx1 + margin_x, dx2 - margin_x
        inner_y1, inner_y2 = dy1 + margin_y, dy2 - margin_y
        self.result = {
            "encoding": message.encoding,
            "depth_shape": [depth_height, depth_width],
            "raw_box": [dx1, dy1, dx2, dy2],
            "inner_box": [inner_x1, inner_y1, inner_x2, inner_y2],
            "whole_frame": summarize(depth, self.args.min_depth, self.args.max_depth),
            "box": summarize(depth[dy1:dy2, dx1:dx2], self.args.min_depth, self.args.max_depth),
            "inner_box_stats": summarize(
                depth[inner_y1:inner_y2, inner_x1:inner_x2],
                self.args.min_depth,
                self.args.max_depth,
            ),
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/StereoNetNode/stereonet_depth")
    parser.add_argument("--box", type=float, nargs=4, required=True, metavar=("X1", "Y1", "X2", "Y2"))
    parser.add_argument("--frame-width", type=int, default=640)
    parser.add_argument("--frame-height", type=int, default=352)
    parser.add_argument("--rotate-180", action="store_true")
    parser.add_argument("--margin", type=float, default=0.15)
    parser.add_argument("--min-depth", type=float, default=0.10)
    parser.add_argument("--max-depth", type=float, default=10.0)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()

    rclpy.init()
    node = DepthProbe(args)
    deadline = time.monotonic() + args.timeout
    try:
        while node.result is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.result is None:
            print(json.dumps({"status": "timeout"}))
            return 1
        print(json.dumps(node.result, ensure_ascii=False, separators=(",", ":")))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
