#!/usr/bin/env python3
"""Detect four material types on RDK X5 and serve annotated MJPEG."""

import argparse
import csv
import os
import signal
import threading
import time
from collections import deque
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
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>救援赛四种物资检测</title>
  <style>
    html,body{margin:0;min-height:100%;background:#111;color:#eee;font-family:sans-serif}
    main{max-width:1200px;margin:auto;padding:20px;text-align:center}
    h1{font-size:22px;font-weight:500}.note{color:#aaa;margin-bottom:14px}
    img{display:block;width:auto;max-width:100%;max-height:calc(100vh - 125px);margin:auto;background:#000}
  </style>
</head>
<body><main>
  <h1>RDK X5 · 132GS · 救援赛四种物资检测</h1>
  <div class="note">绿色：普通；橙色：核心；浅蓝：危险；红色：伤员。安全区由独立 Pose 程序识别。</div>
  <img src="/stream.mjpg" alt="等待相机画面……">
</main></body></html>""".encode("utf-8")


# Class order and anchors from
# competition_four_classes_yolov5s_v1_rdk_raw.metadata.txt.
CLASS_NAMES = (
    "ordinary_green_cube",
    "core_black_triangular_pyramid",
    "casualty_orange_cuboid",
    "safe_zone",
)
CLASS_COLORS = (
    (0, 220, 0),
    (0, 120, 255),
    (0, 0, 255),
    (220, 70, 220),
)
NUM_CLASSES = len(CLASS_NAMES)
HEAD_CHANNELS = 3 * (5 + NUM_CLASSES)

MATERIAL_NAMES = (
    "ordinary_green_cube",
    "core_black_triangular_pyramid",
    "DANGER_lightblue_cube",
    "casualty_orange_cuboid",
)
MATERIAL_COLORS = (
    (0, 220, 0),
    (0, 120, 255),
    (255, 200, 0),
    (0, 0, 255),
)
COLOR_TO_MATERIAL_ID = {
    "green": 0,
    "black": 1,
    "lightblue": 2,
    "orange": 3,
}

ANCHORS = np.asarray(
    [
        [[10.0, 13.0], [16.0, 30.0], [33.0, 23.0]],
        [[30.0, 61.0], [62.0, 45.0], [59.0, 119.0]],
        [[116.0, 90.0], [156.0, 198.0], [373.0, 326.0]],
    ],
    dtype=np.float32,
)


# OpenCV HSV thresholds. Tune this block using actual 132GS camera frames.
# OpenCV hue range is 0..179; saturation/value ranges are 0..255.
GREEN_HSV_LOWER = np.array([35, 55, 35], dtype=np.uint8)
GREEN_HSV_UPPER = np.array([84, 255, 255], dtype=np.uint8)
LIGHTBLUE_HSV_LOWER = np.array([85, 35, 55], dtype=np.uint8)
LIGHTBLUE_HSV_UPPER = np.array([115, 255, 255], dtype=np.uint8)
BLACK_HSV_LOWER = np.array([0, 0, 0], dtype=np.uint8)
BLACK_HSV_UPPER = np.array([179, 255, 80], dtype=np.uint8)
ORANGE_HSV_LOWER = np.array([0, 80, 55], dtype=np.uint8)
ORANGE_HSV_UPPER = np.array([25, 255, 255], dtype=np.uint8)
ORANGE_RED_HSV_LOWER = np.array([170, 80, 55], dtype=np.uint8)
ORANGE_RED_HSV_UPPER = np.array([179, 255, 255], dtype=np.uint8)

# Minimum fraction of matching pixels inside the inner part of a YOLO box.
GREEN_MIN_RATIO = 0.18
LIGHTBLUE_MIN_RATIO = 0.18
BLACK_MIN_RATIO = 0.25
ORANGE_MIN_RATIO = 0.18
COLOR_DOMINANCE_RATIO = 1.35
COLOR_ROI_MARGIN_RATIO = 0.12
COLOR_MIN_ROI_SIDE = 8


def get_hw(properties):
    if properties.layout == "NCHW":
        return int(properties.shape[2]), int(properties.shape[3])
    return int(properties.shape[1]), int(properties.shape[2])


def bgr_to_nv12(image):
    """Convert an even-sized BGR image into a flat NV12 uint8 array."""
    height, width = image.shape[:2]
    if height % 2 or width % 2:
        raise ValueError(f"NV12 requires even dimensions, got {width}x{height}")
    area = height * width
    yuv420p = cv2.cvtColor(image, cv2.COLOR_BGR2YUV_I420).reshape(
        area * 3 // 2
    )
    nv12 = np.empty_like(yuv420p)
    nv12[:area] = yuv420p[:area]
    uv_planar = yuv420p[area:].reshape(2, area // 4)
    nv12[area:] = uv_planar.transpose(1, 0).reshape(area // 2)
    return np.ascontiguousarray(nv12)


def letterbox(image, new_shape, color=(114, 114, 114)):
    """YOLOv5-compatible aspect-ratio resize and symmetric padding."""
    source_height, source_width = image.shape[:2]
    target_height, target_width = new_shape
    ratio = min(
        target_width / float(source_width),
        target_height / float(source_height),
    )
    resized_width = int(round(source_width * ratio))
    resized_height = int(round(source_height * ratio))

    if (resized_width, resized_height) != (source_width, source_height):
        resized = cv2.resize(
            image,
            (resized_width, resized_height),
            interpolation=cv2.INTER_LINEAR,
        )
    else:
        resized = image

    width_padding = target_width - resized_width
    height_padding = target_height - resized_height
    left = int(round(width_padding / 2.0 - 0.1))
    right = int(round(width_padding / 2.0 + 0.1))
    top = int(round(height_padding / 2.0 - 0.1))
    bottom = int(round(height_padding / 2.0 + 0.1))
    padded = cv2.copyMakeBorder(
        resized,
        top,
        bottom,
        left,
        right,
        cv2.BORDER_CONSTANT,
        value=color,
    )
    if padded.shape[:2] != (target_height, target_width):
        raise ValueError(
            f"letterbox produced {padded.shape[1]}x{padded.shape[0]}, "
            f"expected {target_width}x{target_height}"
        )
    return np.ascontiguousarray(padded), ratio, (left, top)


def classify_box_color(frame, x1, y1, x2, y2):
    """Classify the inner part of a YOLO box by its material color."""
    box_width = x2 - x1
    box_height = y2 - y1
    margin_x = int(round(box_width * COLOR_ROI_MARGIN_RATIO))
    margin_y = int(round(box_height * COLOR_ROI_MARGIN_RATIO))
    inner_x1 = max(0, x1 + margin_x)
    inner_y1 = max(0, y1 + margin_y)
    inner_x2 = min(frame.shape[1], x2 - margin_x)
    inner_y2 = min(frame.shape[0], y2 - margin_y)
    roi = frame[inner_y1:inner_y2, inner_x1:inner_x2]

    empty_ratios = {
        "green": 0.0,
        "lightblue": 0.0,
        "black": 0.0,
        "orange": 0.0,
    }
    if (
        roi.size == 0
        or roi.shape[0] < COLOR_MIN_ROI_SIDE
        or roi.shape[1] < COLOR_MIN_ROI_SIDE
    ):
        return "unknown", empty_ratios

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    masks = {
        "green": cv2.inRange(hsv, GREEN_HSV_LOWER, GREEN_HSV_UPPER),
        "lightblue": cv2.inRange(
            hsv,
            LIGHTBLUE_HSV_LOWER,
            LIGHTBLUE_HSV_UPPER,
        ),
        "black": cv2.inRange(hsv, BLACK_HSV_LOWER, BLACK_HSV_UPPER),
        "orange": cv2.bitwise_or(
            cv2.inRange(hsv, ORANGE_HSV_LOWER, ORANGE_HSV_UPPER),
            cv2.inRange(hsv, ORANGE_RED_HSV_LOWER, ORANGE_RED_HSV_UPPER),
        ),
    }
    pixel_count = float(roi.shape[0] * roi.shape[1])
    ratios = {
        name: cv2.countNonZero(mask) / pixel_count
        for name, mask in masks.items()
    }

    minimums = {
        "green": GREEN_MIN_RATIO,
        "lightblue": LIGHTBLUE_MIN_RATIO,
        "black": BLACK_MIN_RATIO,
        "orange": ORANGE_MIN_RATIO,
    }
    eligible = [name for name, value in ratios.items() if value >= minimums[name]]
    if eligible:
        winner = max(eligible, key=ratios.get)
        runner_up = max(
            (value for name, value in ratios.items() if name != winner),
            default=0.0,
        )
        if ratios[winner] >= runner_up * COLOR_DOMINANCE_RATIO:
            return winner, ratios
    return "unknown", ratios


def sigmoid(values):
    values = np.clip(values, -50.0, 50.0)
    return 1.0 / (1.0 + np.exp(-values))


def nms(boxes, scores, threshold, max_detections):
    """Run ordinary NMS over one class of boxes."""
    if boxes.size == 0:
        return np.empty(0, dtype=np.int64)
    order = np.argsort(scores)[::-1]
    keep = []
    while order.size and len(keep) < max_detections:
        current = int(order[0])
        keep.append(current)
        if order.size == 1:
            break
        remaining = order[1:]
        xx1 = np.maximum(boxes[current, 0], boxes[remaining, 0])
        yy1 = np.maximum(boxes[current, 1], boxes[remaining, 1])
        xx2 = np.minimum(boxes[current, 2], boxes[remaining, 2])
        yy2 = np.minimum(boxes[current, 3], boxes[remaining, 3])
        inter_w = np.maximum(0.0, xx2 - xx1)
        inter_h = np.maximum(0.0, yy2 - yy1)
        intersection = inter_w * inter_h
        current_area = max(
            0.0,
            (boxes[current, 2] - boxes[current, 0])
            * (boxes[current, 3] - boxes[current, 1]),
        )
        remaining_area = np.maximum(
            0.0,
            (boxes[remaining, 2] - boxes[remaining, 0])
            * (boxes[remaining, 3] - boxes[remaining, 1]),
        )
        union = current_area + remaining_area - intersection
        iou = intersection / np.maximum(union, 1e-7)
        order = remaining[iou <= threshold]
    return np.asarray(keep, dtype=np.int64)


def classwise_nms(boxes, scores, class_ids, threshold, max_detections):
    """Run NMS independently per class, then keep the global top scores."""
    selected = []
    for class_id in np.unique(class_ids):
        indices = np.flatnonzero(class_ids == class_id)
        local = nms(boxes[indices], scores[indices], threshold, max_detections)
        selected.extend(indices[local].tolist())
    selected.sort(key=lambda index: float(scores[index]), reverse=True)
    return np.asarray(selected[:max_detections], dtype=np.int64)


def material_agnostic_nms(boxes, scores, class_ids, threshold, max_detections):
    """Ignore safe-zone predictions and suppress duplicate material boxes globally."""
    material_indices = np.flatnonzero(class_ids != 3)
    if material_indices.size == 0:
        return np.empty(0, dtype=np.int64)
    local = nms(
        boxes[material_indices],
        scores[material_indices],
        threshold,
        max_detections,
    )
    return material_indices[local]


def output_array(output):
    shape = tuple(int(value) for value in output.properties.shape)
    array = np.asarray(output.buffer)
    if array.dtype != np.float32:
        array = array.astype(np.float32, copy=False)
    expected = int(np.prod(shape))
    if array.size < expected:
        raise ValueError(
            f"output buffer has {array.size} elements, expected {expected}"
        )
    return np.ascontiguousarray(array.reshape(-1)[:expected].reshape(shape))


def decode_yolov5(outputs, input_width, input_height, score_threshold):
    """Decode raw four-class YOLOv5 [1,H,W,27] logits."""
    heads = []
    for output in outputs:
        array = output_array(output)
        if (
            array.ndim != 4
            or array.shape[0] != 1
            or array.shape[-1] != HEAD_CHANNELS
        ):
            raise ValueError(f"unexpected YOLO output shape {array.shape}")
        heads.append(array[0])

    # Associate 80/40/20 grids with small/medium/large anchors even if the
    # runtime changes the returned output order.
    heads.sort(key=lambda item: item.shape[0] * item.shape[1], reverse=True)
    all_boxes = []
    all_scores = []
    all_class_ids = []

    for level, prediction in enumerate(heads):
        grid_height, grid_width, channels = prediction.shape
        if channels != HEAD_CHANNELS:
            raise ValueError(f"unexpected channel count {channels}")
        prediction = prediction.reshape(
            grid_height,
            grid_width,
            3,
            5 + NUM_CLASSES,
        )
        activated = sigmoid(prediction)
        class_ids = np.argmax(activated[..., 5:], axis=-1)
        class_probability = np.max(activated[..., 5:], axis=-1)
        confidence = activated[..., 4] * class_probability
        ys, xs, anchor_ids = np.nonzero(confidence >= score_threshold)
        if xs.size == 0:
            continue

        selected = activated[ys, xs, anchor_ids]
        stride_x = input_width / float(grid_width)
        stride_y = input_height / float(grid_height)
        centers_x = (selected[:, 0] * 2.0 - 0.5 + xs) * stride_x
        centers_y = (selected[:, 1] * 2.0 - 0.5 + ys) * stride_y
        widths = (selected[:, 2] * 2.0) ** 2 * ANCHORS[level, anchor_ids, 0]
        heights = (selected[:, 3] * 2.0) ** 2 * ANCHORS[level, anchor_ids, 1]
        boxes = np.column_stack(
            (
                centers_x - widths / 2.0,
                centers_y - heights / 2.0,
                centers_x + widths / 2.0,
                centers_y + heights / 2.0,
            )
        ).astype(np.float32, copy=False)
        all_boxes.append(boxes)
        all_scores.append(confidence[ys, xs, anchor_ids].astype(np.float32))
        all_class_ids.append(class_ids[ys, xs, anchor_ids].astype(np.int64))

    if not all_boxes:
        return (
            np.empty((0, 4), dtype=np.float32),
            np.empty(0, dtype=np.float32),
            np.empty(0, dtype=np.int64),
        )
    return (
        np.concatenate(all_boxes),
        np.concatenate(all_scores),
        np.concatenate(all_class_ids),
    )


def reliable_qos():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class Yolov5CameraNode(Node):
    def __init__(self, args, frames):
        super().__init__("competition_materials_yolov5_camera_web")
        self.args = args
        self.frames = frames
        self.last_error = ""
        self.last_process_time = 0.0
        self.smoothed_fps = 0.0
        self.distance_history = deque(maxlen=args.distance_window)
        self.alert_active = False
        self.missing_frames = 0
        self.last_calibration_write = 0.0
        self.last_alert_log = 0.0
        self.last_measurement_log = 0.0
        self.received_frames = 0
        self.completed_frames = 0

        self.get_logger().info(f"Loading BPU model: {args.model}")
        loaded_models = dnn.load(args.model)
        if not loaded_models:
            raise RuntimeError(f"no model loaded from {args.model}")
        self.model = loaded_models[0]
        self.model_height, self.model_width = get_hw(
            self.model.inputs[0].properties
        )
        output_shapes = [tuple(item.properties.shape) for item in self.model.outputs]
        self.get_logger().info(
            f"Model input {self.model_width}x{self.model_height} NV12; "
            f"outputs={output_shapes}"
        )
        if len(output_shapes) != 3 or any(
            shape[-1] != HEAD_CHANNELS for shape in output_shapes
        ):
            raise RuntimeError(
                "this program requires three four-class YOLOv5 raw outputs "
                f"with {HEAD_CHANNELS} channels, got {output_shapes}"
            )

        qos = reliable_qos() if args.qos == "reliable" else qos_profile_sensor_data
        self.create_subscription(Image, args.topic, self.on_image, qos)
        self.create_timer(5.0, self.report_status)
        self.get_logger().info(
            f"Waiting for {args.topic}; eye={args.eye}; qos={args.qos}"
        )
        self.get_logger().info(
            "Preprocess: YOLOv5 letterbox, padding color=114"
        )
        self.get_logger().info(
            "Material mode: global NMS plus HSV validation; "
            "green=ordinary, black=core, lightblue=danger, orange=casualty; "
            "safe_zone predictions are ignored"
        )

    def report_status(self):
        self.get_logger().info(
            f"Status: received={self.received_frames}, "
            f"completed={self.completed_frames}, "
            f"web_frames={self.frames.sequence}"
        )

    def select_eye(self, combined):
        if self.args.eye == "both":
            return combined
        half = combined.shape[0] // 2
        if half <= 0:
            raise ValueError("combined image height is too small")
        if self.args.eye == "left":
            return combined[:half]
        return combined[half : half * 2]

    def on_image(self, msg):
        self.received_frames += 1
        if self.received_frames == 1:
            self.get_logger().info(
                f"First image: encoding={msg.encoding}, "
                f"size={msg.width}x{msg.height}, step={msg.step}, "
                f"bytes={len(msg.data)}"
            )
        now = time.monotonic()
        if (
            self.args.max_fps > 0
            and now - self.last_process_time < 1.0 / self.args.max_fps
        ):
            return
        self.last_process_time = now

        try:
            started = time.monotonic()
            combined = CameraSubscriber.to_bgr(msg)
            frame = np.ascontiguousarray(self.select_eye(combined))
            original_height, original_width = frame.shape[:2]

            resized, resize_ratio, (pad_x, pad_y) = letterbox(
                frame,
                (self.model_height, self.model_width),
            )
            outputs = self.model.forward(bgr_to_nv12(resized))
            boxes, scores, class_ids = decode_yolov5(
                outputs,
                self.model_width,
                self.model_height,
                self.args.score,
            )
            selected = material_agnostic_nms(
                boxes,
                scores,
                class_ids,
                self.args.nms,
                self.args.max_det,
            )

            measured_targets = []
            class_counts = [0] * len(MATERIAL_NAMES)
            unknown_count = 0
            for index in selected:
                box = boxes[index]
                score = float(scores[index])
                model_class_id = int(class_ids[index])
                x1 = int(
                    np.clip(
                        (box[0] - pad_x) / resize_ratio,
                        0,
                        original_width - 1,
                    )
                )
                y1 = int(
                    np.clip(
                        (box[1] - pad_y) / resize_ratio,
                        0,
                        original_height - 1,
                    )
                )
                x2 = int(
                    np.clip(
                        (box[2] - pad_x) / resize_ratio,
                        0,
                        original_width - 1,
                    )
                )
                y2 = int(
                    np.clip(
                        (box[3] - pad_y) / resize_ratio,
                        0,
                        original_height - 1,
                    )
                )
                if x2 <= x1 or y2 <= y1:
                    continue
                box_width = x2 - x1
                box_height = y2 - y1
                size_px = float(np.sqrt(box_width * box_height))
                detected_color, color_ratios = classify_box_color(
                    frame,
                    x1,
                    y1,
                    x2,
                    y2,
                )
                material_id = COLOR_TO_MATERIAL_ID.get(detected_color)
                color_accepted = material_id is not None
                if color_accepted:
                    class_counts[material_id] += 1
                    class_name = MATERIAL_NAMES[material_id]
                    color = MATERIAL_COLORS[material_id]
                else:
                    unknown_count += 1
                    class_name = f"{CLASS_NAMES[model_class_id]}_color_unknown"
                    color = (0, 255, 255)

                distance_cm = None
                if (
                    color_accepted
                    and self.args.distance_a > 0.0
                    and size_px > 0.0
                ):
                    distance_cm = self.args.distance_a / size_px + self.args.distance_b
                if color_accepted:
                    measured_targets.append(
                        (size_px, distance_cm, score, box_width, box_height)
                    )
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                detail = f"S={size_px:.1f}px"
                if distance_cm is not None:
                    detail = f"{distance_cm:.1f}cm | {detail}"
                cv2.putText(
                    frame,
                    f"{class_name} {score:.2f} | {detail}",
                    (x1, max(24, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    color,
                    2,
                    cv2.LINE_AA,
                )
                color_detail = (
                    f"HSV G={color_ratios['green']:.2f} "
                    f"B={color_ratios['lightblue']:.2f} "
                    f"K={color_ratios['black']:.2f} "
                    f"O={color_ratios['orange']:.2f}"
                )
                cv2.putText(
                    frame,
                    color_detail,
                    (x1, min(original_height - 8, y2 + 22)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    color,
                    1,
                    cv2.LINE_AA,
                )

            # Use the largest color-validated target for calibration and alert.
            # With the same physical target, the largest box is normally nearest.
            primary = max(measured_targets, key=lambda item: item[0], default=None)
            if primary is None:
                self.missing_frames += 1
                if self.missing_frames >= self.args.missing_clear_frames:
                    self.distance_history.clear()
                    self.alert_active = False
            else:
                self.missing_frames = 0
                size_px, raw_distance_cm, score, box_width, box_height = primary
                if now - self.last_measurement_log >= 1.0:
                    measurement = (
                        f"Target: size={size_px:.1f} px, "
                        f"box={box_width}x{box_height}, score={score:.3f}"
                    )
                    if raw_distance_cm is not None and np.isfinite(raw_distance_cm):
                        measurement += f", distance={raw_distance_cm:.1f} cm"
                    self.get_logger().info(measurement)
                    self.last_measurement_log = now
                if self.args.calibration_cm > 0.0:
                    self.write_calibration_sample(
                        now,
                        self.args.calibration_cm,
                        size_px,
                        box_width,
                        box_height,
                        score,
                    )
                if raw_distance_cm is not None and np.isfinite(raw_distance_cm):
                    self.distance_history.append(float(raw_distance_cm))
                    stable_distance = float(np.median(self.distance_history))
                    if len(self.distance_history) >= self.args.alert_confirm_frames:
                        if not self.alert_active and stable_distance <= self.args.near_cm:
                            self.alert_active = True
                        elif (
                            self.alert_active
                            and stable_distance
                            > self.args.near_cm + self.args.clear_margin_cm
                        ):
                            self.alert_active = False
                    if self.alert_active:
                        cv2.rectangle(
                            frame,
                            (0, 0),
                            (original_width, 62),
                            (0, 0, 220),
                            thickness=-1,
                        )
                        cv2.putText(
                            frame,
                            f"WARNING: target too close  {stable_distance:.1f} cm",
                            (16, 42),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.9,
                            (255, 255, 255),
                            2,
                            cv2.LINE_AA,
                        )
                        if now - self.last_alert_log >= 1.0:
                            self.get_logger().warn(
                                f"Target too close: {stable_distance:.1f} cm "
                                f"(threshold {self.args.near_cm:.1f} cm)"
                            )
                            self.last_alert_log = now

            if self.args.calibration_cm > 0.0:
                cv2.putText(
                    frame,
                    f"CALIBRATION {self.args.calibration_cm:.1f} cm",
                    (16, 66),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.72,
                    (0, 165, 255),
                    2,
                    cv2.LINE_AA,
                )

            elapsed = max(time.monotonic() - started, 1e-6)
            current_fps = 1.0 / elapsed
            self.smoothed_fps = (
                current_fps
                if self.smoothed_fps == 0.0
                else self.smoothed_fps * 0.9 + current_fps * 0.1
            )
            cv2.putText(
                frame,
                f"BPU {self.smoothed_fps:.1f} FPS | "
                f"O {class_counts[0]} C {class_counts[1]} "
                f"D {class_counts[2]} H {class_counts[3]} U {unknown_count}",
                (16, 96 if self.alert_active else 32),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.75,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )

            ok, encoded = cv2.imencode(
                ".jpg",
                frame,
                [cv2.IMWRITE_JPEG_QUALITY, self.args.quality],
            )
            if ok:
                self.frames.update(encoded.tobytes())
                self.completed_frames += 1
                if self.completed_frames == 1:
                    self.get_logger().info(
                        "First inference and JPEG frame completed"
                    )
            self.last_error = ""
        except Exception as exc:
            message = f"{type(exc).__name__}: {exc}"
            if message != self.last_error:
                self.get_logger().error(message)
                self.last_error = message

    def write_calibration_sample(
        self, now, distance_cm, size_px, box_width, box_height, score
    ):
        if now - self.last_calibration_write < self.args.calibration_interval:
            return
        path = os.path.abspath(self.args.calibration_log)
        parent = os.path.dirname(path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        new_file = not os.path.exists(path) or os.path.getsize(path) == 0
        with open(path, "a", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            if new_file:
                writer.writerow(
                    [
                        "timestamp",
                        "distance_cm",
                        "size_px",
                        "box_width",
                        "box_height",
                        "score",
                    ]
                )
            writer.writerow(
                [
                    f"{time.time():.3f}",
                    f"{distance_cm:.3f}",
                    f"{size_px:.3f}",
                    int(box_width),
                    int(box_height),
                    f"{score:.6f}",
                ]
            )
        self.get_logger().info(
            f"Calibration: distance={distance_cm:.1f} cm, "
            f"size={size_px:.1f} px, score={score:.3f}"
        )
        self.last_calibration_write = now


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/image_combine_raw")
    parser.add_argument(
        "--model",
        default=(
            "/home/sunrise/gs132_web/models/"
            "competition_four_classes_yolov5s_v1_640x640_nv12.bin"
        ),
    )
    parser.add_argument("--eye", choices=("left", "right", "both"), default="left")
    parser.add_argument("--qos", choices=("reliable", "sensor"), default="reliable")
    parser.add_argument("--score", type=float, default=0.25)
    parser.add_argument("--nms", type=float, default=0.45)
    parser.add_argument("--max-det", type=int, default=20)
    parser.add_argument("--max-fps", type=float, default=15.0)
    parser.add_argument("--distance-a", type=float, default=0.0)
    parser.add_argument("--distance-b", type=float, default=0.0)
    parser.add_argument("--near-cm", type=float, default=30.0)
    parser.add_argument("--clear-margin-cm", type=float, default=5.0)
    parser.add_argument("--distance-window", type=int, default=7)
    parser.add_argument("--alert-confirm-frames", type=int, default=3)
    parser.add_argument("--missing-clear-frames", type=int, default=3)
    parser.add_argument("--calibration-cm", type=float, default=0.0)
    parser.add_argument(
        "--calibration-log", default="./distance_calibration.csv"
    )
    parser.add_argument("--calibration-interval", type=float, default=0.5)
    parser.add_argument("--quality", type=int, default=80, choices=range(1, 101))
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8088)
    return parser.parse_args()


def main():
    args = parse_args()
    if not 0.0 <= args.score <= 1.0:
        raise ValueError("--score must be between 0 and 1")
    if not 0.0 <= args.nms <= 1.0:
        raise ValueError("--nms must be between 0 and 1")
    if args.max_det < 1:
        raise ValueError("--max-det must be at least 1")
    if args.distance_window < 1 or args.alert_confirm_frames < 1:
        raise ValueError("distance window and alert confirmation must be positive")
    if args.alert_confirm_frames > args.distance_window:
        raise ValueError("alert confirmation cannot exceed distance window")
    if args.near_cm <= 0.0 or args.clear_margin_cm < 0.0:
        raise ValueError("distance thresholds are invalid")

    frames = FrameStore()
    placeholder = np.zeros((360, 640, 3), dtype=np.uint8)
    cv2.putText(
        placeholder,
        "Waiting for ROS camera frames...",
        (75, 185),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.9,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )
    ok, encoded = cv2.imencode(".jpg", placeholder)
    if ok:
        frames.update(encoded.tobytes())
    rclpy.init()
    node = Yolov5CameraNode(args, frames)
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
