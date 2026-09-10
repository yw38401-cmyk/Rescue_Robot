#!/usr/bin/env python3
"""Align the vehicle axis to the safe-zone material-area centre.

This node deliberately publishes the same read-only ``alignment.json``
contract used by the material approach controller.  It never opens the robot
gateway and never emits a motion command.
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


POSE_RUNTIME = Path(__file__).resolve().parents[1] / "safezone_pose_runtime"
sys.path.insert(0, str(POSE_RUNTIME))
import safezone_pose_camera_web as pose
from camera_web import CameraSubscriber


TARGET_NAME = "safe_zone_material_area"
MATERIAL_POINT_INDICES = (0, 4, 5, 3)


PAGE = """<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>安全区物资区中轴对准</title><style>
html,body{margin:0;background:#111;color:#eee;font-family:sans-serif}main{text-align:center}
h1{font-size:22px}.status{padding:12px;background:#292929;font-size:22px}
img{display:block;max-width:100%;max-height:calc(100vh - 120px);margin:auto;background:#000}
</style></head><body><main><h1>安全区左侧物资区 · 中轴对准</h1>
<div class="status" id="s">等待视觉结果</div><img src="/stream.mjpg">
<script>setInterval(async()=>{try{let r=await fetch('/alignment.json',{cache:'no-store'});
let j=await r.json();document.getElementById('s').textContent=
`${j.state||'waiting'} · ${j.message||''}`;}catch(e){}},200);</script></main></body></html>""".encode()


def box_iou(first, second):
    x1 = max(float(first[0]), float(second[0]))
    y1 = max(float(first[1]), float(second[1]))
    x2 = min(float(first[2]), float(second[2]))
    y2 = min(float(first[3]), float(second[3]))
    intersection = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    first_area = max(0.0, float(first[2]) - float(first[0])) * max(
        0.0, float(first[3]) - float(first[1]))
    second_area = max(0.0, float(second[2]) - float(second[0])) * max(
        0.0, float(second[3]) - float(second[1]))
    union = first_area + second_area - intersection
    return intersection / union if union > 0.0 else 0.0


def choose_material_area(candidates):
    """Fail closed when the frame contains zero or multiple usable zones."""
    usable = [item for item in candidates if item.get("material_pose_valid") is True]
    if len(usable) != 1:
        return None, "waiting" if not usable else "ambiguous"
    return usable[0], "selected"


def material_polygon_center(points):
    polygon = np.asarray(points, dtype=np.float32)[list(MATERIAL_POINT_INDICES)]
    return polygon, np.mean(polygon, axis=0)


def alignment_state(center_x, image_width, fx, angle_tolerance_deg):
    axis_x = float(image_width) / 2.0
    error_px = float(center_x) - axis_x
    tolerance_px = abs(float(fx) * math.tan(math.radians(angle_tolerance_deg)))
    tolerance_px = max(1.0, tolerance_px)
    if abs(error_px) <= tolerance_px:
        return "aligned", error_px, tolerance_px
    return ("left" if error_px < 0.0 else "right"), error_px, tolerance_px


def depth_patch_bounds(center, polygon, frame_shape, depth_shape, rotate_180):
    """Map a small polygon-centre ROI back into the raw StereoNet depth image."""
    frame_h, frame_w = frame_shape
    depth_h, depth_w = depth_shape
    polygon = np.asarray(polygon, dtype=np.float32)
    span_x = max(8.0, float(np.ptp(polygon[:, 0])) * 0.12)
    span_y = max(8.0, float(np.ptp(polygon[:, 1])) * 0.12)
    x1 = float(center[0]) - span_x
    x2 = float(center[0]) + span_x
    y1 = float(center[1]) - span_y
    y2 = float(center[1]) + span_y
    dx1 = int(np.clip(math.floor(x1 * depth_w / frame_w), 0, depth_w - 1))
    dx2 = int(np.clip(math.ceil(x2 * depth_w / frame_w), dx1 + 1, depth_w))
    dy1 = int(np.clip(math.floor(y1 * depth_h / frame_h), 0, depth_h - 1))
    dy2 = int(np.clip(math.ceil(y2 * depth_h / frame_h), dy1 + 1, depth_h))
    if rotate_180:
        dx1, dx2 = depth_w - dx2, depth_w - dx1
        dy1, dy2 = depth_h - dy2, depth_h - dy1
    return dx1, dy1, dx2, dy2


def ros_stamp_seconds(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


class ResultStore:
    def __init__(self):
        self.condition = threading.Condition()
        self.jpeg = None
        self.jpeg_sequence = 0
        self.alignment = {
            "state": "waiting", "aligned": False,
            "message": "等待安全区Pose画面", "operation_mode": "search",
        }

    def update_jpeg(self, jpeg):
        with self.condition:
            self.jpeg = jpeg
            self.jpeg_sequence += 1
            self.condition.notify_all()

    def wait_jpeg(self, previous, timeout=2.0):
        with self.condition:
            self.condition.wait_for(
                lambda: self.jpeg_sequence != previous, timeout)
            return self.jpeg_sequence, self.jpeg

    def update_alignment(self, value):
        with self.condition:
            self.alignment = dict(value)

    def alignment_snapshot(self):
        with self.condition:
            return dict(self.alignment)


def make_handler(store, pause_file, depth_result_file):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                content = PAGE
                content_type = "text/html; charset=utf-8"
            elif path == "/alignment.json":
                value = store.alignment_snapshot()
                if pause_file and Path(pause_file).exists():
                    value["state"] = "measuring"
                    value["message"] = "车辆已停车，正在切换双目测深"
                    value["aligned"] = False
                content = json.dumps(
                    value, ensure_ascii=False, separators=(",", ":")).encode()
                content_type = "application/json; charset=utf-8"
            elif path == "/depth-result.json":
                try:
                    value = json.loads(Path(depth_result_file).read_text())
                except (OSError, ValueError, TypeError):
                    value = {}
                content = json.dumps(value, separators=(",", ":")).encode()
                content_type = "application/json"
            elif path == "/stream.mjpg":
                self.send_response(HTTPStatus.OK)
                self.send_header(
                    "Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                sequence = -1
                try:
                    while True:
                        sequence, jpeg = store.wait_jpeg(sequence)
                        if jpeg is None:
                            continue
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpeg)}\r\n\r\n".encode()
                            + jpeg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

        def log_message(self, _format, *_args):
            return
    return Handler


class SafeZoneReturnNode(Node):
    def __init__(self, args, store):
        super().__init__(f"safezone_return_{args.operation_mode}")
        self.args = args
        self.store = store
        self.received_frames = 0
        self.completed_frames = 0
        self.input_dropped = 0
        self.last_process_time = 0.0
        self.last_web_time = 0.0
        self.aligned_frames = 0
        self.track_box = None
        self.angle_history = deque(maxlen=args.angle_window)
        self.depth_lock = threading.Lock()
        self.depth_m = None
        self.depth_time = 0.0
        self.pending_condition = threading.Condition()
        self.pending_image = None
        self.stop_event = threading.Event()
        self.camera_epoch = None
        self.last_camera_stamp = 0.0

        models = pose.dnn.load(args.model)
        if not models:
            raise RuntimeError(f"no model loaded from {args.model}")
        self.model = models[0]
        self.model_height, self.model_width = pose.get_hw(
            self.model.inputs[0].properties)
        shapes = [tuple(int(v) for v in item.properties.shape)
                  for item in self.model.outputs]
        if len(shapes) != 1 or pose.POSE_CHANNELS not in shapes[0]:
            raise RuntimeError(f"unexpected safe-zone Pose outputs: {shapes}")

        qos = pose.reliable_qos() if args.qos == "reliable" else pose.qos_profile_sensor_data
        self.create_subscription(Image, args.topic, self.on_image, qos)
        if args.operation_mode == "depth":
            self.create_subscription(Image, args.depth_topic, self.on_depth, qos)
        self.worker = threading.Thread(
            target=self.inference_loop, name="safezone-latest-frame", daemon=True)
        self.worker.start()

    def destroy_node(self):
        self.stop_event.set()
        with self.pending_condition:
            self.pending_condition.notify_all()
        self.worker.join(timeout=2.0)
        return super().destroy_node()

    def on_image(self, message):
        self.received_frames += 1
        with self.pending_condition:
            if self.pending_image is not None:
                self.input_dropped += 1
            self.pending_image = message
            self.pending_condition.notify()

    def on_depth(self, message):
        try:
            depth = self.image_to_depth_m(message)
        except Exception as error:
            self.get_logger().error(f"depth conversion failed: {error}")
            return
        with self.depth_lock:
            self.depth_m = depth
            self.depth_time = time.monotonic()

    @staticmethod
    def image_to_depth_m(message):
        encoding = message.encoding.lower()
        if encoding in ("32fc1", "32fc"):
            array = np.frombuffer(message.data, dtype=np.float32)
            depth = array.reshape(message.height, message.step // 4)[:, :message.width]
            depth = np.ascontiguousarray(depth)
            finite = depth[np.isfinite(depth) & (depth > 0.0)]
            if finite.size and float(np.median(finite)) > 20.0:
                depth *= 0.001
            return depth
        if encoding in ("16uc1", "mono16", "16sc1"):
            array = np.frombuffer(message.data, dtype=np.uint16)
            depth = array.reshape(message.height, message.step // 2)[:, :message.width]
            return np.ascontiguousarray(depth, dtype=np.float32) * 0.001
        raise ValueError(f"unsupported depth encoding {message.encoding!r}")

    def inference_loop(self):
        while not self.stop_event.is_set():
            with self.pending_condition:
                self.pending_condition.wait_for(
                    lambda: self.pending_image is not None or self.stop_event.is_set(),
                    timeout=0.2)
                message = self.pending_image
                self.pending_image = None
            if message is not None:
                self.process_image(message)

    def frame_is_current_camera(self, message):
        epoch_path = os.environ.get("CAMERA_EPOCH_FILE", "")
        if not epoch_path:
            return True
        try:
            epoch = float(Path(epoch_path).read_text())
        except (OSError, ValueError):
            return False
        stamp = ros_stamp_seconds(message)
        if stamp < epoch - 0.25 or stamp <= self.last_camera_stamp:
            return False
        if epoch != self.camera_epoch:
            self.camera_epoch = epoch
            self.track_box = None
            self.aligned_frames = 0
            self.angle_history.clear()
        self.last_camera_stamp = stamp
        return True

    def select_frame(self, message):
        frame = CameraSubscriber.to_bgr(message)
        if self.args.combined:
            half = frame.shape[0] // 2
            frame = frame[:half] if self.args.eye == "left" else frame[half:half * 2]
        if self.args.rotate_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        if self.args.processing_width and frame.shape[1] != self.args.processing_width:
            height = int(round(frame.shape[0] * self.args.processing_width / frame.shape[1]))
            frame = cv2.resize(frame, (self.args.processing_width, height))
        return np.ascontiguousarray(frame)

    def expected_lock(self):
        if self.args.operation_mode != "depth" or not self.args.expected_target_file:
            return True, TARGET_NAME, None
        try:
            value = json.loads(Path(self.args.expected_target_file).read_text())
            name = str(value["name"])
            captured = float(value["captured_monotonic_s"])
            sequence = int(value["observation_sequence"])
        except (OSError, ValueError, TypeError, KeyError):
            return False, "", None
        age = time.monotonic() - captured
        matched = name == TARGET_NAME and 0.0 <= age <= self.args.expected_target_max_age
        return matched, name, sequence

    def measure_depth(self, center, polygon, frame_shape, now):
        with self.depth_lock:
            depth = self.depth_m
            age = now - self.depth_time if self.depth_time else float("inf")
        if depth is None or age > self.args.max_depth_age:
            return None
        bounds = depth_patch_bounds(
            center, polygon, frame_shape, depth.shape, self.args.rotate_180)
        x1, y1, x2, y2 = bounds
        values = depth[y1:y2, x1:x2]
        valid = values[
            np.isfinite(values)
            & (values >= self.args.min_depth)
            & (values <= self.args.max_depth)]
        if valid.size < self.args.min_depth_samples:
            return None
        low, high = np.percentile(valid, [10.0, self.args.foreground_percentile])
        foreground = valid[(valid >= low) & (valid <= high)]
        if foreground.size < self.args.min_depth_samples:
            foreground = valid
        z = float(np.median(foreground))
        return {"z": z, "range": z, "samples": int(foreground.size)}

    def waiting_result(self, state, message, now):
        self.aligned_frames = 0
        self.angle_history.clear()
        return {
            "state": state, "aligned": False, "message": message,
            "operation_mode": self.args.operation_mode,
            "name": "", "observed_monotonic_s": float(now),
            "observed_wall_s": time.time(),
            "observation_sequence": self.completed_frames + 1,
            "completed_frames": self.completed_frames + 1,
            "standoff_mm": int(round(self.args.near_cm * 10.0)),
        }

    def process_image(self, message):
        now = time.monotonic()
        if self.args.max_fps > 0 and now - self.last_process_time < 1.0 / self.args.max_fps:
            return
        if self.args.operation_mode == "search" and self.args.pause_inference_file:
            if Path(self.args.pause_inference_file).exists():
                return
        if not self.frame_is_current_camera(message):
            return
        self.last_process_time = now
        try:
            frame = self.select_frame(message)
            height, width = frame.shape[:2]
            padded, ratio, padding = pose.letterbox(
                frame, (self.model_height, self.model_width))
            outputs = self.model.forward(pose.bgr_to_nv12(padded))
            boxes, scores, keypoints = pose.decode_pose(
                outputs, self.args.score, self.args.nms, self.args.max_det)
            candidates = []
            for box, score, model_points in zip(boxes, scores, keypoints):
                mapped_box = np.asarray([
                    (box[0] - padding[0]) / ratio,
                    (box[1] - padding[1]) / ratio,
                    (box[2] - padding[0]) / ratio,
                    (box[3] - padding[1]) / ratio,
                ], dtype=np.float32)
                mapped_box[[0, 2]] = np.clip(mapped_box[[0, 2]], 0, width - 1)
                mapped_box[[1, 3]] = np.clip(mapped_box[[1, 3]], 0, height - 1)
                points = pose.unletterbox_points(
                    model_points[:, :2], ratio, padding, width, height)
                visible = model_points[:, 2] >= self.args.keypoint_score
                valid = all(bool(visible[index]) for index in MATERIAL_POINT_INDICES)
                polygon, center = material_polygon_center(points)
                candidates.append({
                    "box": tuple(float(v) for v in mapped_box),
                    "score": float(score), "points": points,
                    "visible": visible, "polygon": polygon, "center": center,
                    "material_pose_valid": valid,
                })

            selected, selection_state = choose_material_area(candidates)
            if selected is None:
                text = ("未得到完整物资区四点" if selection_state == "waiting"
                        else "画面中存在多个有效安全区，拒绝选择")
                result = self.waiting_result(selection_state, text, now)
            else:
                current_box = selected["box"]
                if self.track_box is None or box_iou(
                        self.track_box, current_box) >= self.args.search_lock_iou:
                    same_track = True
                else:
                    same_track = False
                    self.aligned_frames = 0
                    self.angle_history.clear()
                self.track_box = current_box
                center = selected["center"]
                state, error_px, tolerance_px = alignment_state(
                    center[0], width, self.args.fx, self.args.align_angle_deg)
                raw_angle = math.degrees(math.atan2(error_px, self.args.fx))
                self.angle_history.append(raw_angle)
                angle = float(np.median(np.asarray(self.angle_history)))
                if state == "aligned" and same_track:
                    self.aligned_frames += 1
                elif state != "aligned":
                    self.aligned_frames = 0
                aligned = (
                    state == "aligned"
                    and self.aligned_frames >= self.args.align_confirm_frames)
                state = "aligned" if aligned else state
                lock_matched, expected_name, lock_sequence = self.expected_lock()
                measurement = None
                if self.args.operation_mode == "depth" and lock_matched:
                    measurement = self.measure_depth(
                        center, selected["polygon"], (height, width), now)
                result = {
                    "state": state, "aligned": bool(aligned),
                    "message": (
                        "安全区物资区中心已对准" if aligned
                        else f"安全区物资区中心在中轴{state}侧"),
                    "operation_mode": self.args.operation_mode,
                    "name": TARGET_NAME, "model_name": "safezone_pose_far_aware_v2",
                    "score": selected["score"],
                    "center_x": float(center[0]), "center_y": float(center[1]),
                    "axis_x": width / 2.0, "error_px": float(error_px),
                    "raw_angle_deg": float(raw_angle), "angle_deg": angle,
                    "tolerance_px": float(tolerance_px),
                    # Legacy controller field: 1 means the selected centre is
                    # inside the configured angular band; no polygon coverage
                    # claim is made by this adapter.
                    "box_inside_ratio": 1.0 if state == "aligned" else 0.0,
                    "required_box_inside_ratio": 0.90,
                    "confirm_count": int(self.aligned_frames),
                    "material_polygon": selected["polygon"].tolist(),
                    "target_lock_matched": bool(lock_matched),
                    "expected_target_name": expected_name,
                    "target_lock_sequence": lock_sequence,
                    "range": measurement["range"] if measurement else None,
                    "z": measurement["z"] if measurement else None,
                    "depth_samples": measurement["samples"] if measurement else 0,
                    "observed_monotonic_s": float(now),
                    "observed_wall_s": time.time(),
                    "observation_sequence": self.completed_frames + 1,
                    "completed_frames": self.completed_frames + 1,
                    "standoff_mm": int(round(self.args.near_cm * 10.0)),
                    "classification_source": "safezone_pose",
                }

                polygon = np.rint(selected["polygon"]).astype(np.int32)
                pose.draw_translucent_polygon(frame, polygon, (0, 210, 0), 0.20)
                cv2.circle(frame, tuple(np.rint(center).astype(int)), 7,
                           (255, 255, 0), -1, cv2.LINE_AA)
                cv2.line(frame, (width // 2, 0), (width // 2, height - 1),
                         (0, 255, 255), 2)
            self.completed_frames += 1
            result["completed_frames"] = self.completed_frames
            result["observation_sequence"] = self.completed_frames
            self.store.update_alignment(result)
            if self.args.web_fps >= 0 and (
                    self.args.web_fps == 0
                    or now - self.last_web_time >= 1.0 / max(self.args.web_fps, 1e-6)):
                ok, encoded = cv2.imencode(
                    ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.args.quality])
                if ok:
                    self.store.update_jpeg(encoded.tobytes())
                    self.last_web_time = now
        except Exception as error:
            self.get_logger().error(f"safe-zone inference failed: {error}")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--operation-mode", choices=("search", "depth"), default="search")
    parser.add_argument("--topic", default="/image_raw")
    parser.add_argument("--depth-topic", default="/StereoNetNode/stereonet_depth")
    parser.add_argument("--model", required=True)
    parser.add_argument("--eye", choices=("left", "right"), default="left")
    parser.add_argument("--combined", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--rotate-180", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--qos", choices=("reliable", "sensor"), default="reliable")
    parser.add_argument("--score", type=float, default=0.20)
    parser.add_argument("--nms", type=float, default=0.45)
    parser.add_argument(
        "--keypoint-score", type=float,
        default=float(os.environ.get("SAFE_ZONE_KEYPOINT_SCORE", "0.50")))
    parser.add_argument("--min-visible", type=int, default=4)
    parser.add_argument("--max-det", type=int, default=5)
    parser.add_argument("--max-fps", type=float, default=15.0)
    parser.add_argument("--web-fps", type=float, default=5.0)
    parser.add_argument("--processing-width", type=int, default=640)
    parser.add_argument("--quality", type=int, default=70)
    parser.add_argument("--near-cm", type=float, default=30.0)
    parser.add_argument("--align-confirm-frames", type=int, default=2)
    parser.add_argument("--align-angle-deg", type=float, default=2.0)
    parser.add_argument("--angle-window", type=int, default=5)
    parser.add_argument("--search-lock-iou", type=float, default=0.15)
    parser.add_argument("--expected-target-file", default="")
    parser.add_argument("--expected-target-max-age", type=float, default=10.0)
    parser.add_argument("--pause-inference-file", default="")
    parser.add_argument("--external-depth-result-file", default="")
    parser.add_argument("--min-depth", type=float, default=0.12)
    parser.add_argument("--max-depth", type=float, default=4.0)
    parser.add_argument("--max-depth-age", type=float, default=0.6)
    parser.add_argument("--foreground-percentile", type=float, default=45.0)
    parser.add_argument("--min-depth-samples", type=int, default=12)
    parser.add_argument("--fx", type=float, default=234.5592382)
    parser.add_argument("--fy", type=float, default=234.5592382)
    parser.add_argument("--cx", type=float, default=321.7507877)
    parser.add_argument("--cy", type=float, default=175.5910811)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8090)
    # Compatibility options supplied by the shared v3 supervisor.
    for name in ("safe-zone-score", "safe-zone-confirm-frames",
                 "safe-zone-lost-frames", "safe-zone-track-iou",
                 "safe-zone-material-side", "safe-zone-divider-x-ratio",
                 "search-acquire-score", "search-lock-lost-frames",
                 "search-align-gap-frames", "search-align-latch-sec",
                 "search-far-end-y-ratio", "search-far-min-half-width-px",
                 "max-det", "depth-targets", "align-box-inside-ratio",
                 "center-config"):
        if not any(action.dest == name.replace("-", "_") for action in parser._actions):
            parser.add_argument("--" + name)
    return parser.parse_args()


def main():
    args = parse_args()
    if not 0.0 < args.score <= 1.0 or not 0.0 < args.keypoint_score <= 1.0:
        raise ValueError("score thresholds must be in (0, 1]")
    if args.align_confirm_frames < 2:
        raise ValueError("at least two real frames are required for alignment")
    if not 0.1 <= args.near_cm <= 400.0:
        raise ValueError("standoff must be within 1..4000 mm")
    store = ResultStore()
    placeholder = np.zeros((360, 640, 3), dtype=np.uint8)
    cv2.putText(placeholder, "Waiting for safe-zone frames...", (60, 185),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    ok, encoded = cv2.imencode(".jpg", placeholder)
    if ok:
        store.update_jpeg(encoded.tobytes())

    rclpy.init()
    node = SafeZoneReturnNode(args, store)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    server = ThreadingHTTPServer(
        (args.host, args.port),
        make_handler(store, args.pause_inference_file,
                     args.external_depth_result_file))

    def stop(_signum=None, _frame=None):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f"Safe-zone return page: http://<RDK-IP>:{args.port}")
    try:
        server.serve_forever()
    finally:
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
