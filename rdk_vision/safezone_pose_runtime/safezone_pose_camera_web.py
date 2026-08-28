#!/usr/bin/env python3
"""Run the independent safe-zone YOLOv8 Pose model on RDK X5."""

import argparse
import signal
import threading
import time
from http.server import ThreadingHTTPServer

import cv2
import numpy as np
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

try:
    from hobot_dnn import pyeasy_dnn as dnn
except ImportError:
    from hobot_dnn_rdkx5 import pyeasy_dnn as dnn

from camera_web import CameraSubscriber, FrameStore, make_handler


PAGE = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>安全区检测与关键点</title><style>
html,body{margin:0;min-height:100%;background:#111;color:#eee;font-family:sans-serif}
main{max-width:1200px;margin:auto;padding:20px;text-align:center}
h1{font-size:22px;font-weight:500}.note{color:#aaa;margin-bottom:14px}
img{display:block;width:auto;max-width:100%;max-height:calc(100vh - 125px);margin:auto;background:#000}
</style></head><body><main><h1>RDK X5 · 安全区检测与关键点</h1>
<div class="note">紫色：安全区；绿色：物资区；橙色：伤员区；黄色：隔板</div>
<img src="/stream.mjpg" alt="等待相机画面……"></main></body></html>""".encode("utf-8")


KEYPOINT_NAMES = (
    "material_near",
    "casualty_near",
    "casualty_far",
    "material_far",
    "divider_near",
    "divider_far",
)
KEYPOINT_COLORS = (
    (0, 255, 0),
    (0, 140, 255),
    (0, 140, 255),
    (0, 255, 0),
    (0, 255, 255),
    (0, 255, 255),
)
MATERIAL_POLYGON = (0, 4, 5, 3)
CASUALTY_POLYGON = (4, 1, 2, 5)
POSE_CHANNELS = 23
NUM_KEYPOINTS = 6


def get_hw(properties):
    shape = tuple(int(v) for v in properties.shape)
    layout = str(properties.layout)
    if layout == "NCHW":
        return shape[2], shape[3]
    if layout == "NHWC":
        return shape[1], shape[2]
    if len(shape) == 4 and shape[1] in (1, 3):
        return shape[2], shape[3]
    if len(shape) == 4:
        return shape[1], shape[2]
    raise ValueError(f"unsupported input shape/layout: {shape}, {layout}")


def bgr_to_nv12(image):
    height, width = image.shape[:2]
    if height % 2 or width % 2:
        raise ValueError(f"NV12 requires even dimensions, got {width}x{height}")
    area = height * width
    i420 = cv2.cvtColor(image, cv2.COLOR_BGR2YUV_I420).reshape(area * 3 // 2)
    nv12 = np.empty_like(i420)
    nv12[:area] = i420[:area]
    uv = i420[area:].reshape(2, area // 4)
    nv12[area:] = uv.transpose(1, 0).reshape(area // 2)
    return np.ascontiguousarray(nv12)


def letterbox(image, new_shape, color=(114, 114, 114)):
    source_h, source_w = image.shape[:2]
    target_h, target_w = new_shape
    ratio = min(target_w / float(source_w), target_h / float(source_h))
    resized_w = int(round(source_w * ratio))
    resized_h = int(round(source_h * ratio))
    resized = cv2.resize(image, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)
    pad_w = target_w - resized_w
    pad_h = target_h - resized_h
    left = int(round(pad_w / 2.0 - 0.1))
    right = int(round(pad_w / 2.0 + 0.1))
    top = int(round(pad_h / 2.0 - 0.1))
    bottom = int(round(pad_h / 2.0 + 0.1))
    padded = cv2.copyMakeBorder(
        resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color
    )
    return np.ascontiguousarray(padded), ratio, (left, top)


def output_array(output):
    shape = tuple(int(v) for v in output.properties.shape)
    array = np.asarray(output.buffer)
    if array.dtype != np.float32:
        array = array.astype(np.float32, copy=False)
    expected = int(np.prod(shape))
    if array.size < expected:
        raise ValueError(f"output has {array.size} values, expected {expected}")
    return np.ascontiguousarray(array.reshape(-1)[:expected].reshape(shape))


def nms(boxes, scores, threshold, max_detections):
    if boxes.size == 0:
        return np.empty(0, dtype=np.int64)
    order = np.argsort(scores)[::-1]
    keep = []
    while order.size and len(keep) < max_detections:
        current = int(order[0])
        keep.append(current)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(boxes[current, 0], boxes[rest, 0])
        yy1 = np.maximum(boxes[current, 1], boxes[rest, 1])
        xx2 = np.minimum(boxes[current, 2], boxes[rest, 2])
        yy2 = np.minimum(boxes[current, 3], boxes[rest, 3])
        intersection = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        area0 = np.maximum(0.0, boxes[current, 2] - boxes[current, 0]) * np.maximum(
            0.0, boxes[current, 3] - boxes[current, 1]
        )
        area1 = np.maximum(0.0, boxes[rest, 2] - boxes[rest, 0]) * np.maximum(
            0.0, boxes[rest, 3] - boxes[rest, 1]
        )
        iou = intersection / np.maximum(area0 + area1 - intersection, 1e-7)
        order = rest[iou <= threshold]
    return np.asarray(keep, dtype=np.int64)


def decode_pose(outputs, score_threshold, nms_threshold, max_detections):
    if len(outputs) != 1:
        raise ValueError(f"expected one Pose output, got {len(outputs)}")
    # RDK Runtime may expose this tensor as either (1, 23, 8400) or
    # (1, 23, 8400, 1). Remove every singleton wrapper dimension so both
    # layouts are decoded as the same (23, 8400) prediction matrix.
    array = np.squeeze(np.asarray(output_array(outputs[0])))
    if array.shape == (POSE_CHANNELS, 8400):
        prediction = array.transpose(1, 0)
    elif array.shape == (8400, POSE_CHANNELS):
        prediction = array
    elif array.ndim == 2 and array.shape[0] == POSE_CHANNELS:
        prediction = array.transpose(1, 0)
    elif array.ndim == 2 and array.shape[1] == POSE_CHANNELS:
        prediction = array
    else:
        raise ValueError(f"unexpected Pose output shape {array.shape}")

    scores = prediction[:, 4]
    candidates = np.flatnonzero(scores >= score_threshold)
    if candidates.size == 0:
        return (
            np.empty((0, 4), dtype=np.float32),
            np.empty(0, dtype=np.float32),
            np.empty((0, NUM_KEYPOINTS, 3), dtype=np.float32),
        )
    selected = prediction[candidates]
    xywh = selected[:, :4]
    boxes = np.column_stack(
        (
            xywh[:, 0] - xywh[:, 2] / 2.0,
            xywh[:, 1] - xywh[:, 3] / 2.0,
            xywh[:, 0] + xywh[:, 2] / 2.0,
            xywh[:, 1] + xywh[:, 3] / 2.0,
        )
    ).astype(np.float32, copy=False)
    keypoints = selected[:, 5:].reshape(-1, NUM_KEYPOINTS, 3)
    selected_scores = scores[candidates].astype(np.float32, copy=False)
    keep = nms(boxes, selected_scores, nms_threshold, max_detections)
    return boxes[keep], selected_scores[keep], keypoints[keep]


def unletterbox_points(points, ratio, padding, width, height):
    result = points.copy()
    result[:, 0] = np.clip((result[:, 0] - padding[0]) / ratio, 0, width - 1)
    result[:, 1] = np.clip((result[:, 1] - padding[1]) / ratio, 0, height - 1)
    return result


def draw_translucent_polygon(frame, points, color, alpha=0.20):
    overlay = frame.copy()
    cv2.fillPoly(overlay, [points], color)
    cv2.addWeighted(overlay, alpha, frame, 1.0 - alpha, 0.0, dst=frame)
    cv2.polylines(frame, [points], True, color, 3, cv2.LINE_AA)


def reliable_qos():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class SafeZonePoseNode(Node):
    def __init__(self, args, frames):
        super().__init__("safezone_pose_camera_web")
        self.args = args
        self.frames = frames
        self.received_frames = 0
        self.completed_frames = 0
        self.last_process_time = 0.0
        self.smoothed_fps = 0.0
        self.last_error = ""

        self.get_logger().info(f"Loading BPU model: {args.model}")
        models = dnn.load(args.model)
        if not models:
            raise RuntimeError(f"no model loaded from {args.model}")
        self.model = models[0]
        self.model_height, self.model_width = get_hw(self.model.inputs[0].properties)
        output_shapes = [tuple(int(v) for v in x.properties.shape) for x in self.model.outputs]
        self.get_logger().info(
            f"Model input={self.model_width}x{self.model_height} NV12; outputs={output_shapes}"
        )
        if len(output_shapes) != 1 or POSE_CHANNELS not in output_shapes[0]:
            raise RuntimeError(
                f"expected one YOLOv8 Pose output containing {POSE_CHANNELS} channels, "
                f"got {output_shapes}"
            )

        qos = reliable_qos() if args.qos == "reliable" else qos_profile_sensor_data
        self.create_subscription(Image, args.topic, self.on_image, qos)
        self.create_timer(5.0, self.report_status)
        self.get_logger().info(
            f"Waiting for {args.topic}; eye={args.eye}; score={args.score}; "
            f"keypoint={args.keypoint_score}"
        )

    def report_status(self):
        self.get_logger().info(
            f"Status: received={self.received_frames}, completed={self.completed_frames}, "
            f"web_frames={self.frames.sequence}"
        )

    def select_eye(self, combined):
        if self.args.eye == "both":
            return combined
        half = combined.shape[0] // 2
        if half <= 0:
            raise ValueError("combined image height is too small")
        return combined[:half] if self.args.eye == "left" else combined[half : half * 2]

    def on_image(self, msg):
        self.received_frames += 1
        now = time.monotonic()
        if self.args.max_fps > 0 and now - self.last_process_time < 1.0 / self.args.max_fps:
            return
        self.last_process_time = now
        try:
            started = time.monotonic()
            combined = CameraSubscriber.to_bgr(msg)
            frame = np.ascontiguousarray(self.select_eye(combined))
            height, width = frame.shape[:2]
            padded, ratio, padding = letterbox(
                frame, (self.model_height, self.model_width)
            )
            outputs = self.model.forward(bgr_to_nv12(padded))
            boxes, scores, keypoints = decode_pose(
                outputs, self.args.score, self.args.nms, self.args.max_det
            )

            pose_count = 0
            for box, score, model_points in zip(boxes, scores, keypoints):
                mapped_box = np.asarray(
                    [
                        (box[0] - padding[0]) / ratio,
                        (box[1] - padding[1]) / ratio,
                        (box[2] - padding[0]) / ratio,
                        (box[3] - padding[1]) / ratio,
                    ],
                    dtype=np.float32,
                )
                mapped_box[[0, 2]] = np.clip(mapped_box[[0, 2]], 0, width - 1)
                mapped_box[[1, 3]] = np.clip(mapped_box[[1, 3]], 0, height - 1)
                x1, y1, x2, y2 = mapped_box.astype(np.int32)
                if x2 <= x1 or y2 <= y1:
                    continue

                points = unletterbox_points(
                    model_points[:, :2], ratio, padding, width, height
                )
                visibility = model_points[:, 2]
                visible = visibility >= self.args.keypoint_score
                pose_mode = (
                    int(np.count_nonzero(visible)) >= self.args.min_visible
                    and visible[4]
                    and visible[5]
                )

                if pose_mode:
                    pose_count += 1
                    material_ok = all(visible[i] for i in MATERIAL_POLYGON)
                    casualty_ok = all(visible[i] for i in CASUALTY_POLYGON)
                    if material_ok:
                        polygon = np.rint(points[list(MATERIAL_POLYGON)]).astype(np.int32)
                        draw_translucent_polygon(frame, polygon, (0, 210, 0))
                        center = tuple(np.rint(polygon.mean(axis=0)).astype(int))
                        cv2.putText(frame, "MATERIAL", center, cv2.FONT_HERSHEY_SIMPLEX,
                                    0.55, (0, 255, 0), 2, cv2.LINE_AA)
                    if casualty_ok:
                        polygon = np.rint(points[list(CASUALTY_POLYGON)]).astype(np.int32)
                        draw_translucent_polygon(frame, polygon, (0, 120, 255))
                        center = tuple(np.rint(polygon.mean(axis=0)).astype(int))
                        cv2.putText(frame, "CASUALTY", center, cv2.FONT_HERSHEY_SIMPLEX,
                                    0.55, (0, 165, 255), 2, cv2.LINE_AA)
                    divider = np.rint(points[[4, 5]]).astype(np.int32)
                    cv2.line(frame, tuple(divider[0]), tuple(divider[1]),
                             (0, 255, 255), 3, cv2.LINE_AA)
                    for i, point in enumerate(points):
                        if not visible[i]:
                            continue
                        px, py = np.rint(point).astype(int)
                        cv2.circle(frame, (px, py), 5, KEYPOINT_COLORS[i], -1, cv2.LINE_AA)
                        cv2.putText(frame, str(i), (px + 6, py - 6),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                                    KEYPOINT_COLORS[i], 2, cv2.LINE_AA)

                color = (220, 70, 220)
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                mode = f"POSE {np.count_nonzero(visible)}/6" if pose_mode else "FAR bbox only"
                cv2.putText(
                    frame, f"safe_zone {float(score):.2f} | {mode}",
                    (x1, max(24, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.62, color, 2, cv2.LINE_AA,
                )

            elapsed = max(time.monotonic() - started, 1e-6)
            fps = 1.0 / elapsed
            self.smoothed_fps = fps if self.smoothed_fps == 0 else self.smoothed_fps * 0.9 + fps * 0.1
            cv2.putText(
                frame, f"BPU {self.smoothed_fps:.1f} FPS | zones {len(boxes)} pose {pose_count}",
                (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.72,
                (0, 255, 255), 2, cv2.LINE_AA,
            )
            ok, encoded = cv2.imencode(
                ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.args.quality]
            )
            if ok:
                self.frames.update(encoded.tobytes())
                self.completed_frames += 1
            self.last_error = ""
        except Exception as exc:
            message = f"{type(exc).__name__}: {exc}"
            if message != self.last_error:
                self.get_logger().error(message)
                self.last_error = message


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/image_combine_raw")
    parser.add_argument(
        "--model",
        default="./models/safezone_pose_far_aware_v2_640x640_nv12.bin",
    )
    parser.add_argument("--eye", choices=("left", "right", "both"), default="left")
    parser.add_argument("--qos", choices=("reliable", "sensor"), default="reliable")
    parser.add_argument("--score", type=float, default=0.20)
    parser.add_argument("--nms", type=float, default=0.45)
    parser.add_argument("--keypoint-score", type=float, default=0.50)
    parser.add_argument("--min-visible", type=int, default=4)
    parser.add_argument("--max-det", type=int, default=5)
    parser.add_argument("--max-fps", type=float, default=15.0)
    parser.add_argument("--quality", type=int, default=80, choices=range(1, 101))
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8089)
    return parser.parse_args()


def main():
    args = parse_args()
    for name, value in (
        ("score", args.score), ("nms", args.nms),
        ("keypoint-score", args.keypoint_score),
    ):
        if not 0.0 <= value <= 1.0:
            raise ValueError(f"--{name} must be between 0 and 1")
    if not 1 <= args.min_visible <= NUM_KEYPOINTS:
        raise ValueError("--min-visible must be between 1 and 6")
    if args.max_det < 1:
        raise ValueError("--max-det must be positive")

    frames = FrameStore()
    placeholder = np.zeros((360, 640, 3), dtype=np.uint8)
    cv2.putText(placeholder, "Waiting for ROS camera frames...", (75, 185),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2, cv2.LINE_AA)
    ok, encoded = cv2.imencode(".jpg", placeholder)
    if ok:
        frames.update(encoded.tobytes())

    rclpy.init()
    node = SafeZonePoseNode(args, frames)
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(frames, PAGE))

    def stop(_signum=None, _frame=None):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f"Open http://<RDK-IP>:{args.port}")
    try:
        server.serve_forever()
    finally:
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2)


if __name__ == "__main__":
    main()
