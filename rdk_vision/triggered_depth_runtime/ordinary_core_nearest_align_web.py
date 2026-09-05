#!/usr/bin/env python3
"""Select the nearest YOLO target and report vehicle-centerline alignment."""

import argparse
import csv
import json
import math
import os
import signal
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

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

from camera_web import CameraSubscriber, FrameStore
from continuous_target_selector import select_nearest_valid_targets
from search_nv12 import prepare_search_frame


def filter_targets_by_name_prefix(targets, prefix):
    """Keep only explicitly requested material names; empty means no filter."""
    normalized_prefix = str(prefix or "").strip()
    if not normalized_prefix:
        return list(targets)
    return [
        target
        for target in targets
        if str(target.get("name", "")).startswith(normalized_prefix)
    ]


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    """Allow the supervisor to rebind the same port after a phase switch."""

    allow_reuse_address = True
    daemon_threads = True


PAGE = """<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>最近物资中轴线对准</title>
  <style>
    html,body{margin:0;min-height:100%;background:#111;color:#eee;font-family:sans-serif}
    main{width:min(98vw,1700px);margin:auto;padding:10px;text-align:center}
    h1{font-size:20px;font-weight:500;margin:5px}.note{color:#aaa;margin:5px 0 9px}
    img{display:block;width:100%;height:auto;margin:auto;background:#000}
    .legend{display:flex;gap:16px;justify-content:center;flex-wrap:wrap;margin:8px}.dot{display:inline-block;width:12px;height:12px;border:2px solid;margin-right:5px;vertical-align:-1px}
    #alignment{font-size:24px;font-weight:700;padding:10px;margin:8px 0;border-radius:8px;background:#292929;color:#ddd}
    #alignment.aligned{background:#087a36;color:#fff}#alignment.left,#alignment.right{background:#6b5200;color:#fff}
    #safe-zone{font-size:18px;padding:7px;margin:8px 0;border-radius:8px;background:#292929;color:#bbb}
    #safe-zone.stable{background:#713071;color:#fff}#safe-zone.candidate{color:#ff9cff}#safe-zone.held{background:#6b5200;color:#fff}
    table{width:100%;border-collapse:collapse;margin-top:8px;background:#181818}th,td{padding:7px;border:1px solid #333}th{color:#aaa}
  </style>
</head>
<body><main>
  <h1>RDK X5 · GS130W · 最近物资中轴线对准</h1>
  <div class="legend"><span><i class="dot" style="border-color:#00dc00"></i>普通</span><span><i class="dot" style="border-color:#ff7800"></i>核心/伤员</span><span><i class="dot" style="border-color:#ff0000"></i>危险</span><span><i class="dot" style="border-color:#ffff00"></i>待确认</span></div>
  <div id="alignment">等待目标和深度数据</div>
  <div id="safe-zone">等待安全区检测结果</div>
  <div class="note" id="performance">推理帧率 -- FPS，处理耗时 -- ms</div>
  <img id="video" src="/stream.mjpg" alt="等待相机画面……">
  <div class="note">目标中心点必须位于青色和橙色边界之间，并且相对车身中轴角度接近0°；框内覆盖率只作观察，不参与判定</div>
  <table><thead><tr><th>顺序</th><th>目标</th><th>前向深度 Z</th><th>相机直线距离 R</th><th>最近目标角度</th><th>有效深度点</th></tr></thead><tbody id="targets"><tr><td colspan="6">等待数据</td></tr></tbody></table>
  <script>
  async function refresh(){try{
    const [d,a,s,z]=await Promise.all([
      fetch('/targets.json',{cache:'no-store'}).then(r=>r.json()),
      fetch('/alignment.json',{cache:'no-store'}).then(r=>r.json()),
      fetch('/depth-result.json',{cache:'no-store'}).then(r=>r.json()),
      fetch('/safe-zone.json',{cache:'no-store'}).then(r=>r.json())
    ]);
    const rows=d.length?d:(s.status==='confirmed'?[{rank:'快照',z:s.z_m,range:s.range_m,samples:s.samples}]:[]);
    document.getElementById('targets').innerHTML=rows.length?rows.map(x=>`<tr><td>#${x.rank}</td><td>${x.name||'--'}</td><td>${x.z==null?'--':Number(x.z).toFixed(2)+' m'}</td><td>${x.range==null?'--':Number(x.range).toFixed(2)+' m'}</td><td>${x.rank===1&&a.raw_angle_deg!=null?Number(a.raw_angle_deg).toFixed(1)+'°':'--'}</td><td>${x.samples||0}</td></tr>`).join(''):'<tr><td colspan="6">当前没有有效目标距离</td></tr>';
    const e=document.getElementById('alignment');e.className=a.state||'';e.textContent=a.message||'等待目标和深度数据';
    const zoneOrder=z.zone_order_configured?(z.material_zone_side==='left'?'方向：左物资 / 右伤员':'方向：右物资 / 左伤员'):'方向未配置';
    const partition=`${zoneOrder}；分区：${z.partition_message||'等待透视几何结果'}`;
    const zone=document.getElementById('safe-zone');zone.className=z.state||'';zone.textContent=`安全区：${z.message||'等待结果'}${z.detected?`，置信度 ${(100*(z.score||0)).toFixed(1)}%，连续 ${z.confirm_count||0}/${z.required_confirm_frames||0} 帧`:''}，${partition}`;
    const inference=a.inference_paused?'暂停':`${(a.fps||0).toFixed(1)} FPS / ${(a.processing_ms||0).toFixed(1)} ms`;
    document.getElementById('performance').textContent=`模式 ${a.operation_mode||'--'}，阶段 ${a.search_stage||'--'}，推理 ${inference}，预处理 ${(a.preprocess_ms||0).toFixed(1)} ms，BPU ${(a.inference_ms||0).toFixed(1)} ms，后处理 ${(a.postprocess_ms||0).toFixed(1)} ms，JPEG ${(a.jpeg_ms||0).toFixed(1)} ms，输入丢弃 ${a.input_dropped||0} 帧`;
  }catch(e){}}
  const video=document.getElementById('video');
  let reconnectTimer=null;
  video.addEventListener('error',()=>{
    if(reconnectTimer!==null)return;
    reconnectTimer=setTimeout(()=>{
      reconnectTimer=null;
      video.src='/stream.mjpg?t='+Date.now();
    },1000);
  });
  setInterval(refresh,300);refresh();
  </script>
</main></body></html>""".encode("utf-8")


class DistanceFrameStore(FrameStore):
    def __init__(self):
        super().__init__()
        self.targets = []
        self.alignment = {
            "state": "waiting",
            "message": "等待目标和深度数据",
        }
        self.safe_zone = {
            "state": "waiting",
            "message": "等待安全区检测结果",
            "detected": False,
            "stable": False,
        }

    def update_targets(self, targets):
        with self.condition:
            self.targets = targets

    def target_snapshot(self):
        with self.condition:
            return list(self.targets)

    def update_alignment(self, alignment):
        with self.condition:
            self.alignment = dict(alignment)

    def alignment_snapshot(self):
        with self.condition:
            return dict(self.alignment)

    def update_safe_zone(self, safe_zone):
        with self.condition:
            self.safe_zone = dict(safe_zone)

    def safe_zone_snapshot(self):
        with self.condition:
            return dict(self.safe_zone)


def make_clean_handler(frames, page, depth_result_file=""):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(page)
                return
            if self.path == "/targets.json":
                content = json.dumps(
                    frames.target_snapshot(), separators=(",", ":")
                ).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(content)
                return
            if self.path == "/alignment.json":
                content = json.dumps(
                    frames.alignment_snapshot(),
                    ensure_ascii=False,
                    separators=(",", ":"),
                ).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(content)
                return
            if self.path == "/safe-zone.json":
                content = json.dumps(
                    frames.safe_zone_snapshot(),
                    ensure_ascii=False,
                    separators=(",", ":"),
                ).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(content)
                return
            if self.path == "/depth-result.json":
                result = {}
                if depth_result_file:
                    try:
                        result = json.loads(
                            Path(depth_result_file).read_text(encoding="utf-8")
                        )
                    except (OSError, ValueError, TypeError):
                        result = {}
                content = json.dumps(result, separators=(",", ":")).encode(
                    "utf-8"
                )
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(content)
                return
            if self.path == "/stream.mjpg":
                self.send_response(HTTPStatus.OK)
                self.send_header(
                    "Content-Type", "multipart/x-mixed-replace; boundary=frame"
                )
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                sequence = -1
                try:
                    while True:
                        sequence, jpeg = frames.wait_next(sequence)
                        if jpeg is None:
                            continue
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                        )
                        self.wfile.write(
                            f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(jpeg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            self.send_error(HTTPStatus.NOT_FOUND)

        def log_message(self, _format, *_args):
            return

    return Handler


def load_center_config(path):
    """Load the two-line corridor saved by vehicle_center_range_web."""
    config_path = Path(path).expanduser().resolve()
    values = json.loads(config_path.read_text(encoding="utf-8"))
    config = {}
    for side in ("left", "right"):
        points = values[side]
        if not isinstance(points, list) or len(points) != 2:
            raise ValueError(f"{side} must contain exactly two points")
        config[side] = []
        for point in points:
            x = float(point["x"])
            y = float(point["y"])
            if not np.isfinite(x) or not np.isfinite(y):
                raise ValueError("corridor point contains a non-finite value")
            if not 0.0 <= x <= 1.0 or not 0.0 <= y <= 1.0:
                raise ValueError("corridor point coordinates must be in [0, 1]")
            config[side].append({"x": x, "y": y})
    return config_path, config


def load_expected_target(path, max_age, now=None):
    """Load the fresh SEARCH target lock used by the gated DEPTH stage."""
    if not path:
        return None
    try:
        values = json.loads(Path(path).read_text(encoding="utf-8"))
        name = str(values["name"])
        sequence = int(values["observation_sequence"])
        captured = float(values["captured_monotonic_s"])
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError):
        return None
    current = time.monotonic() if now is None else float(now)
    age = current - captured
    if not name or sequence < 0 or not math.isfinite(captured):
        return None
    if age < -0.25 or age > max_age:
        return None
    return {
        "name": name,
        "observation_sequence": sequence,
        "captured_monotonic_s": captured,
    }


def select_locked_depth_target(stereo_targets, expected_target):
    """Bind DEPTH to the SEARCH identity and calibrated vehicle corridor."""
    if expected_target is None:
        return None, 0
    matching = [
        target
        for target in stereo_targets
        if target.get("model_name", target.get("name"))
        == expected_target["name"]
    ]
    if len(matching) == 1:
        return matching[0], 1
    if not matching:
        return None, 0

    # SEARCH already placed its chosen target on the vehicle axis. If DEPTH
    # sees several objects of the same class, use that calibrated geometry as
    # the instance key instead of rejecting the whole burst or choosing by
    # class alone. A candidate outside the corridor can never win.
    centered = [
        target for target in matching
        if target.get("center_inside_corridor") is True
    ]
    if not centered:
        return None, len(matching)
    centered.sort(
        key=lambda target: (
            float(target.get("axis_error_px", float("inf"))),
            float(target.get("range", float("inf"))),
        )
    )
    return centered[0], len(matching)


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
# 132GS现场绿色块受自动白平衡影响会有一部分像素跨入浅蓝Hue区。
# 仅当YOLO本身也判断为普通绿块时，允许绿色比例在浅蓝的90%以上解开近邻平票。
ORDINARY_GREEN_NEAR_TIE_RATIO = 0.90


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


def choose_validated_color(ratios, model_name=""):
    """Fuse HSV evidence with a narrow model-assisted green tie-break."""
    if (
        ratios["lightblue"] >= LIGHTBLUE_MIN_RATIO
        and ratios["lightblue"]
        >= ratios["green"] * COLOR_DOMINANCE_RATIO
    ):
        return "lightblue"
    if (
        ratios["green"] >= GREEN_MIN_RATIO
        and ratios["green"]
        >= ratios["lightblue"] * COLOR_DOMINANCE_RATIO
    ):
        return "green"
    if (
        model_name == "ordinary_green_cube"
        and ratios["green"] >= GREEN_MIN_RATIO
        and ratios["green"]
        >= ratios["lightblue"] * ORDINARY_GREEN_NEAR_TIE_RATIO
    ):
        return "green"
    if ratios["orange"] >= ORANGE_MIN_RATIO:
        return "orange"
    if ratios["black"] >= BLACK_MIN_RATIO:
        return "black"
    return "unknown"


def classify_box_color(frame, x1, y1, x2, y2, model_name=""):
    """Classify the inner part of a YOLO box as green, light-blue or black."""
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
        "green": 0.0, "lightblue": 0.0, "orange": 0.0, "black": 0.0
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

    return choose_validated_color(ratios, model_name), ratios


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
    """Ignore safe-zone predictions and suppress duplicate material boxes."""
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


def safe_zone_nms(
        boxes, scores, class_ids, score_threshold, nms_threshold, max_detections):
    """Return only safe-zone detections without changing material selection."""
    safe_zone_indices = np.flatnonzero(
        (class_ids == 3) & (scores >= score_threshold)
    )
    if safe_zone_indices.size == 0:
        return np.empty(0, dtype=np.int64)
    local = nms(
        boxes[safe_zone_indices],
        scores[safe_zone_indices],
        nms_threshold,
        max_detections,
    )
    return safe_zone_indices[local]


def box_iou_xyxy(first_box, second_box):
    """Calculate intersection-over-union for two (x1, y1, x2, y2) boxes."""
    if first_box is None or second_box is None:
        return 0.0
    intersection_left = max(float(first_box[0]), float(second_box[0]))
    intersection_top = max(float(first_box[1]), float(second_box[1]))
    intersection_right = min(float(first_box[2]), float(second_box[2]))
    intersection_bottom = min(float(first_box[3]), float(second_box[3]))
    intersection_width = max(0.0, intersection_right - intersection_left)
    intersection_height = max(0.0, intersection_bottom - intersection_top)
    intersection_area = intersection_width * intersection_height
    first_area = max(
        0.0,
        (float(first_box[2]) - float(first_box[0]))
        * (float(first_box[3]) - float(first_box[1])),
    )
    second_area = max(
        0.0,
        (float(second_box[2]) - float(second_box[0]))
        * (float(second_box[3]) - float(second_box[1])),
    )
    union_area = first_area + second_area - intersection_area
    if union_area <= 0.0:
        return 0.0
    return intersection_area / union_area


def update_safe_zone_track(
        previous_box,
        previous_confirm_count,
        previous_missed_frames,
        detected_box,
        required_confirm_frames,
        minimum_track_iou,
        allowed_missed_frames):
    """Confirm a zone, then tolerate a bounded number of missed frames."""
    if detected_box is None:
        missed_frames = previous_missed_frames + 1
        was_stable = (
            previous_box is not None
            and previous_confirm_count >= required_confirm_frames
        )
        if was_stable and missed_frames <= allowed_missed_frames:
            return (
                previous_box,
                previous_confirm_count,
                missed_frames,
                0.0,
                True,
                True,
            )
        return None, 0, 0, 0.0, False, False
    track_iou = box_iou_xyxy(previous_box, detected_box)
    same_zone = previous_box is not None and track_iou >= minimum_track_iou
    confirm_count = previous_confirm_count + 1 if same_zone else 1
    stable = confirm_count >= required_confirm_frames
    return tuple(detected_box), confirm_count, 0, track_iou, stable, False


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
    """Decode raw two-class YOLOv5 [1,H,W,21] logits."""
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
        # A final score cannot exceed objectness. Filter on objectness first so
        # sparse SEARCH frames do not evaluate sigmoid/argmax over every class
        # of all 25,200 anchor positions on the ARM CPU.
        objectness = sigmoid(prediction[..., 4])
        ys, xs, anchor_ids = np.nonzero(objectness >= score_threshold)
        if xs.size == 0:
            continue

        selected = sigmoid(prediction[ys, xs, anchor_ids])
        selected_class_probabilities = selected[:, 5:]
        selected_class_ids = np.argmax(selected_class_probabilities, axis=1)
        selected_class_probability = np.max(
            selected_class_probabilities, axis=1
        )
        selected_confidence = (
            objectness[ys, xs, anchor_ids] * selected_class_probability
        )
        accepted = selected_confidence >= score_threshold
        if not np.any(accepted):
            continue
        ys = ys[accepted]
        xs = xs[accepted]
        anchor_ids = anchor_ids[accepted]
        selected = selected[accepted]
        selected_class_ids = selected_class_ids[accepted]
        selected_confidence = selected_confidence[accepted]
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
        all_scores.append(selected_confidence.astype(np.float32, copy=False))
        all_class_ids.append(selected_class_ids.astype(np.int64, copy=False))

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


def image_to_depth_m(msg):
    """Decode StereoNet depth to metres without rotating its calibrated grid."""
    encoding = msg.encoding.lower()
    if encoding in ("16uc1", "mono16", "16sc1"):
        data = np.frombuffer(msg.data, dtype=np.uint16).reshape(
            msg.height, msg.step // 2
        )[:, : msg.width]
        return data.astype(np.float32) * 0.001
    if encoding in ("32fc1", "32fc"):
        data = np.frombuffer(msg.data, dtype=np.float32).reshape(
            msg.height, msg.step // 4
        )[:, : msg.width].copy()
        finite = data[np.isfinite(data) & (data > 0)]
        if finite.size and float(np.median(finite)) > 20.0:
            data *= 0.001
        return data
    raise ValueError(f"unsupported depth encoding: {msg.encoding}")


class Yolov5CameraNode(Node):
    def __init__(self, args, frames):
        # SEARCH and the gated DEPTH helper are intentionally resident at the
        # same time, so they must not share a ROS node name.
        super().__init__(f"ordinary_core_nearest_align_web_{args.operation_mode}")
        self.args = args
        self.frames = frames
        self.center_config_path, self.center_config = load_center_config(
            args.center_config
        )
        self.center_config_mtime_ns = (
            self.center_config_path.stat().st_mtime_ns
        )
        self.last_center_config_check = 0.0
        self.last_center_config_error = ""
        self.last_error = ""
        self.last_process_time = 0.0
        self.smoothed_fps = 0.0
        self.last_completed_time = 0.0
        self.distance_history = deque(maxlen=args.distance_window)
        self.alert_active = False
        self.missing_frames = 0
        self.last_calibration_write = 0.0
        self.last_alert_log = 0.0
        self.last_measurement_log = 0.0
        self.received_frames = 0
        self.completed_frames = 0
        self.depth_lock = threading.Lock()
        self.depth_m = None
        self.depth_time = 0.0
        self.depth_received = 0
        self.aligned_frames = 0
        self.alignment_active = False
        self.last_alignment_log = 0.0
        self.angle_history = deque(maxlen=args.angle_window)
        self.angle_target_name = None
        self.search_lock_box = None
        self.search_lock_id = 0
        self.search_lock_name = ""
        self.search_lock_color = (0, 255, 255)
        self.search_lock_model_name = ""
        self.search_lock_detected_color = ""
        self.search_lock_color_ratios = {}
        self.search_lock_misses = 0
        self.search_color_overlays = []
        self.search_alignment_latch_until = 0.0
        self.last_search_render_time = 0.0
        self.inference_pause_logged = False
        self.safe_zone_track_box = None
        self.safe_zone_confirm_count = 0
        self.safe_zone_missed_frames = 0
        self.safe_zone_track_score = None

        # ROS callbacks must stay short. The image callback only replaces this
        # one-frame slot, so stale frames are discarded instead of building a
        # latency-producing queue behind a slow inference or JPEG operation.
        self.stop_event = threading.Event()
        self.image_condition = threading.Condition()
        self.pending_image = None
        self.input_dropped = 0
        self.jpeg_condition = threading.Condition()
        self.pending_jpeg_frame = None
        self.web_dropped = 0
        self.jpeg_ms = 0.0
        self.jpeg_frames = 0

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
                "this program requires three two-class YOLOv5 raw outputs "
                f"with {HEAD_CHANNELS} channels, got {output_shapes}"
            )

        qos = reliable_qos() if args.qos == "reliable" else qos_profile_sensor_data
        self.create_subscription(Image, args.topic, self.on_image, qos)
        if args.operation_mode in ("depth", "continuous"):
            self.create_subscription(Image, args.depth_topic, self.on_depth, qos)
        self.create_timer(5.0, self.report_status)
        self.inference_thread = threading.Thread(
            target=self.inference_loop,
            name="yolo-latest-frame",
            daemon=True,
        )
        self.jpeg_thread = threading.Thread(
            target=self.jpeg_loop,
            name="web-jpeg-latest-frame",
            daemon=True,
        )
        self.inference_thread.start()
        self.jpeg_thread.start()
        self.get_logger().info(
            f"Waiting for {args.topic}; mode={args.operation_mode}; "
            f"eye={args.eye}; qos={args.qos}"
        )
        self.get_logger().info(
            "Preprocess: YOLOv5 letterbox, padding color=114"
        )
        self.get_logger().info(
            "Color validation: green=ordinary, black=core, lightblue=hazard, "
            "orange=casualty candidate, mismatch=review"
        )
        self.get_logger().info(
            f"Vehicle-center corridor: {self.center_config_path}; "
            f"left={self.center_config['left']}; "
            f"right={self.center_config['right']}"
        )

    def report_status(self):
        self.get_logger().info(
            f"Status: received={self.received_frames}, "
            f"inferred={self.completed_frames}, input_dropped={self.input_dropped}, "
            f"depth={self.depth_received}, jpeg={self.jpeg_frames}, "
            f"web_dropped={self.web_dropped}, web_frames={self.frames.sequence}"
        )

    def update_safe_zone_observation(
            self,
            selected,
            boxes,
            scores,
            resize_ratio,
            pad_x,
            pad_y,
            frame_shape,
            now):
        """Publish one primary safe-zone detection with temporal stability."""
        frame_height, frame_width = frame_shape
        candidates = []
        for index in selected:
            box = boxes[index]
            mapped_box = (
                int(np.clip((box[0] - pad_x) / resize_ratio, 0, frame_width - 1)),
                int(np.clip((box[1] - pad_y) / resize_ratio, 0, frame_height - 1)),
                int(np.clip((box[2] - pad_x) / resize_ratio, 0, frame_width - 1)),
                int(np.clip((box[3] - pad_y) / resize_ratio, 0, frame_height - 1)),
            )
            x1, y1, x2, y2 = mapped_box
            if x2 <= x1 or y2 <= y1:
                continue
            area_ratio = ((x2 - x1) * (y2 - y1)) / float(
                frame_width * frame_height
            )
            candidates.append(
                {
                    "box": mapped_box,
                    "score": float(scores[index]),
                    "area_ratio": float(area_ratio),
                }
            )

        primary = candidates[0] if candidates else None
        detected_box = primary["box"] if primary is not None else None
        (
            self.safe_zone_track_box,
            self.safe_zone_confirm_count,
            self.safe_zone_missed_frames,
            track_iou,
            stable,
            held_during_dropout,
        ) = update_safe_zone_track(
            self.safe_zone_track_box,
            self.safe_zone_confirm_count,
            self.safe_zone_missed_frames,
            detected_box,
            self.args.safe_zone_confirm_frames,
            self.args.safe_zone_track_iou,
            self.args.safe_zone_lost_frames,
        )
        if primary is not None:
            self.safe_zone_track_score = primary["score"]
        elif not held_during_dropout:
            self.safe_zone_track_score = None

        observation = {
            "state": "absent",
            "message": "当前帧未检测到安全区",
            "detected": False,
            "stable": False,
            "class_id": 3,
            "class_name": "safe_zone",
            "candidate_count": len(candidates),
            "confirm_count": self.safe_zone_confirm_count,
            "required_confirm_frames": self.args.safe_zone_confirm_frames,
            "minimum_track_iou": self.args.safe_zone_track_iou,
            "track_iou": float(track_iou),
            "observed_this_frame": primary is not None,
            "held_during_dropout": bool(held_during_dropout),
            "missed_frames": self.safe_zone_missed_frames,
            "allowed_missed_frames": self.args.safe_zone_lost_frames,
            "observation_sequence": int(self.completed_frames + 1),
            "observed_monotonic_s": float(now),
            "operation_mode": self.args.operation_mode,
            "partition_method": "projective_geometry_required",
            "zone_order_configured": (
                self.args.safe_zone_material_side != "unconfigured"
            ),
            "partition_configured": False,
            "partition_state": (
                "geometry_unverified"
                if self.args.safe_zone_material_side != "unconfigured"
                else "unconfigured"
            ),
            "partition_message": (
                "斜视透视几何尚未确认，禁止使用检测框平分结果投放"
                if self.args.safe_zone_material_side != "unconfigured"
                else "尚未配置物资区位于安全区左侧或右侧"
            ),
            "material_zone_side": self.args.safe_zone_material_side,
            "legacy_divider_x_ratio": self.args.safe_zone_divider_x_ratio,
        }
        active_box = self.safe_zone_track_box
        if active_box is not None:
            x1, y1, x2, y2 = active_box
            center_x = (x1 + x2) / 2.0
            center_y = (y1 + y2) / 2.0
            if held_during_dropout:
                state = "held"
                message = "安全区短时漏检，保持最近稳定结果"
            else:
                state = "stable" if stable else "candidate"
                message = (
                    "安全区检测稳定"
                    if stable
                    else "安全区连续帧确认中"
                )
            observation.update(
                {
                    "state": state,
                    "message": message,
                    "detected": True,
                    "stable": bool(stable),
                    "score": self.safe_zone_track_score,
                    "box": {"x1": x1, "y1": y1, "x2": x2, "y2": y2},
                    "center_x_px": float(center_x),
                    "center_y_px": float(center_y),
                    "center_x_ratio": float(center_x / frame_width),
                    "center_y_ratio": float(center_y / frame_height),
                    "width_ratio": float((x2 - x1) / frame_width),
                    "height_ratio": float((y2 - y1) / frame_height),
                    "area_ratio": float(
                        ((x2 - x1) * (y2 - y1))
                        / float(frame_width * frame_height)
                    ),
                }
            )
        self.frames.update_safe_zone(observation)
        return observation

    @staticmethod
    def describe_safe_subzone(box, frame_width, frame_height):
        """Build explicit pixel and normalized geometry for one delivery subzone."""
        x1, y1, x2, y2 = box
        center_x = (x1 + x2) / 2.0
        center_y = (y1 + y2) / 2.0
        return {
            "box": {"x1": x1, "y1": y1, "x2": x2, "y2": y2},
            "center_x_px": float(center_x),
            "center_y_px": float(center_y),
            "center_x_ratio": float(center_x / frame_width),
            "center_y_ratio": float(center_y / frame_height),
        }

    @staticmethod
    def draw_safe_zone(frame, observation):
        """Draw the independent safe-zone result without marking it as material."""
        if not observation["detected"]:
            return
        box = observation["box"]
        if observation["held_during_dropout"]:
            color = (0, 165, 255)
        elif observation["stable"]:
            color = (220, 70, 220)
        else:
            color = (255, 0, 255)
        cv2.rectangle(
            frame,
            (box["x1"], box["y1"]),
            (box["x2"], box["y2"]),
            color,
            3,
        )
        if observation["held_during_dropout"]:
            label = (
                f"SAFE ZONE HOLD {observation['missed_frames']}/"
                f"{observation['allowed_missed_frames']}"
            )
        else:
            label = (
                f"SAFE ZONE {'STABLE' if observation['stable'] else 'CHECK'} "
                f"{observation['confirm_count']}/"
                f"{observation['required_confirm_frames']}"
            )
        text_y = max(18, box["y1"] - 6)
        cv2.putText(
            frame,
            label,
            (box["x1"], text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            color,
            2,
            cv2.LINE_AA,
        )

    def stop_workers(self):
        """Wake and stop both background workers before destroying the node."""
        self.stop_event.set()
        with self.image_condition:
            self.image_condition.notify_all()
        with self.jpeg_condition:
            self.jpeg_condition.notify_all()
        self.inference_thread.join(timeout=2.0)
        self.jpeg_thread.join(timeout=2.0)

    def inference_loop(self):
        """Run YOLO on the newest available image and never on stale backlog."""
        while not self.stop_event.is_set():
            with self.image_condition:
                image_ready = self.image_condition.wait_for(
                    lambda: self.pending_image is not None
                    or self.stop_event.is_set(),
                    timeout=0.5,
                )
                if self.stop_event.is_set():
                    break
                # A slow first MIPI frame can legitimately exceed this
                # timeout.  An empty slot means "keep waiting", not a ROS
                # image message that can be sent to the decoder.
                if not image_ready or self.pending_image is None:
                    continue
                msg = self.pending_image
                self.pending_image = None

            if self.args.max_fps > 0.0:
                deadline = self.last_process_time + 1.0 / self.args.max_fps
                remaining = deadline - time.monotonic()
                if remaining > 0.0 and self.stop_event.wait(remaining):
                    break
                # A newer frame may have arrived while rate limiting. Prefer it.
                with self.image_condition:
                    if self.pending_image is not None:
                        msg = self.pending_image
                        self.pending_image = None
                        self.input_dropped += 1

            self.last_process_time = time.monotonic()
            self.process_image(msg)

    def queue_jpeg(self, frame):
        if self.args.web_fps < 0.0 or frame is None or frame.size == 0:
            return
        with self.jpeg_condition:
            if self.pending_jpeg_frame is not None:
                self.web_dropped += 1
            self.pending_jpeg_frame = frame
            self.jpeg_condition.notify()

    def jpeg_loop(self):
        """Encode the newest annotated frame without blocking perception."""
        last_encode_time = 0.0
        while not self.stop_event.is_set():
            with self.jpeg_condition:
                jpeg_ready = self.jpeg_condition.wait_for(
                    lambda: self.pending_jpeg_frame is not None
                    or self.stop_event.is_set(),
                    timeout=0.5,
                )
                if self.stop_event.is_set():
                    break
                if not jpeg_ready or self.pending_jpeg_frame is None:
                    continue
                frame = self.pending_jpeg_frame
                self.pending_jpeg_frame = None

            if self.args.web_fps > 0.0:
                deadline = last_encode_time + 1.0 / self.args.web_fps
                remaining = deadline - time.monotonic()
                if remaining > 0.0 and self.stop_event.wait(remaining):
                    break
                with self.jpeg_condition:
                    if self.pending_jpeg_frame is not None:
                        frame = self.pending_jpeg_frame
                        self.pending_jpeg_frame = None
                        self.web_dropped += 1

            started = time.monotonic()
            ok, encoded = cv2.imencode(
                ".jpg",
                frame,
                [cv2.IMWRITE_JPEG_QUALITY, self.args.quality],
            )
            last_encode_time = time.monotonic()
            self.jpeg_ms = (last_encode_time - started) * 1000.0
            if ok:
                self.frames.update(encoded.tobytes())
                self.jpeg_frames += 1
                if self.jpeg_frames == 1:
                    self.get_logger().info("First web JPEG frame completed")

    def reload_center_config_if_changed(self, now):
        """Hot-reload corridor points saved by the calibration web page."""
        if now - self.last_center_config_check < 0.25:
            return
        self.last_center_config_check = now
        try:
            mtime_ns = self.center_config_path.stat().st_mtime_ns
            if mtime_ns == self.center_config_mtime_ns:
                return
            config_path, config = load_center_config(
                self.center_config_path
            )
        except (OSError, KeyError, TypeError, ValueError) as exc:
            message = str(exc)
            if message != self.last_center_config_error:
                self.get_logger().warning(
                    f"Center configuration reload failed; keeping the "
                    f"last valid values: {message}"
                )
                self.last_center_config_error = message
            return

        self.center_config_path = config_path
        self.center_config = config
        self.center_config_mtime_ns = mtime_ns
        self.last_center_config_error = ""
        self.aligned_frames = 0
        self.alignment_active = False
        self.angle_history.clear()
        self.get_logger().info(
            f"Reloaded vehicle-center corridor: "
            f"left={config['left']}; right={config['right']}"
        )

    def add_control_contract(self, alignment, observed_monotonic_s):
        """Attach the freshness and stopping contract consumed by RDK control."""
        alignment.update(
            {
                "observation_sequence": int(self.completed_frames + 1),
                "observed_monotonic_s": float(observed_monotonic_s),
                "standoff_mm": int(round(self.args.near_cm * 10.0)),
                "required_box_inside_ratio": float(
                    self.args.align_box_inside_ratio
                ),
            }
        )
        return alignment

    def select_eye(self, combined):
        frame = combined
        if self.args.combined:
            half = combined.shape[0] // 2
            if self.args.eye == "left":
                frame = combined[:half]
            elif self.args.eye == "right":
                frame = combined[half : half * 2]
        if self.args.rotate_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        return frame

    @staticmethod
    def line_x_at_y(points, y_normalized):
        first, second = points
        delta_y = second["y"] - first["y"]
        if abs(delta_y) < 1e-6:
            return (first["x"] + second["x"]) / 2.0
        ratio = (y_normalized - first["y"]) / delta_y
        return first["x"] + (second["x"] - first["x"]) * ratio

    def corridor_polygon(self, width, height):
        config = self.center_config
        ordered = (
            config["left"][0],
            config["left"][1],
            config["right"][1],
            config["right"][0],
        )
        return np.asarray(
            [
                [
                    int(round(point["x"] * width)),
                    int(round(point["y"] * height)),
                ]
                for point in ordered
            ],
            dtype=np.int32,
        )

    def draw_vehicle_center(self, frame, lightweight=False):
        height, width = frame.shape[:2]
        polygon = self.corridor_polygon(width, height)
        if not lightweight:
            overlay = frame.copy()
            cv2.fillPoly(overlay, [polygon], (0, 150, 0))
            cv2.addWeighted(overlay, 0.16, frame, 0.84, 0.0, frame)

        left = polygon[:2].reshape((-1, 1, 2))
        right = polygon[2:][::-1].reshape((-1, 1, 2))
        cv2.polylines(frame, [left], False, (255, 220, 0), 3, cv2.LINE_AA)
        cv2.polylines(frame, [right], False, (0, 165, 255), 3, cv2.LINE_AA)

    @staticmethod
    def box_iou(first, second):
        if first is None or second is None:
            return 0.0
        x1 = max(first[0], second[0])
        y1 = max(first[1], second[1])
        x2 = min(first[2], second[2])
        y2 = min(first[3], second[3])
        intersection = max(0, x2 - x1) * max(0, y2 - y1)
        first_area = max(1, first[2] - first[0]) * max(1, first[3] - first[1])
        second_area = max(1, second[2] - second[0]) * max(1, second[3] - second[1])
        return intersection / float(first_area + second_area - intersection)

    def axis_error_for_box(self, box, width, height):
        x1, y1, x2, y2 = box
        center_x = (x1 + x2) / 2.0
        center_y_normalized = ((y1 + y2) / 2.0) / float(height)
        left_x = self.line_x_at_y(
            self.center_config["left"], center_y_normalized
        )
        right_x = self.line_x_at_y(
            self.center_config["right"], center_y_normalized
        )
        axis_x = (left_x + right_x) * width / 2.0
        return abs(center_x - axis_x)

    def box_center_inside_corridor(self, box, width, height):
        x1, y1, x2, y2 = box
        center_x = (x1 + x2) / 2.0
        center_y_normalized = ((y1 + y2) / 2.0) / float(height)
        left_x = self.line_x_at_y(
            self.center_config["left"], center_y_normalized
        ) * width
        right_x = self.line_x_at_y(
            self.center_config["right"], center_y_normalized
        ) * width
        left_x, right_x = sorted((left_x, right_x))
        return left_x <= center_x <= right_x

    def choose_search_target(
        self,
        frame_shape,
        boxes,
        scores,
        class_ids,
        selected,
        resize_ratio,
        pad_x,
        pad_y,
        frame,
    ):
        """Acquire with HSV once, then track the locked target using YOLO only."""
        height, width = frame_shape
        candidates = []
        self.search_color_overlays = []
        for index in selected:
            class_id = int(class_ids[index])
            box = boxes[index]
            mapped = (
                int(np.clip((box[0] - pad_x) / resize_ratio, 0, width - 1)),
                int(np.clip((box[1] - pad_y) / resize_ratio, 0, height - 1)),
                int(np.clip((box[2] - pad_x) / resize_ratio, 0, width - 1)),
                int(np.clip((box[3] - pad_y) / resize_ratio, 0, height - 1)),
            )
            if mapped[2] <= mapped[0] or mapped[3] <= mapped[1]:
                continue
            overlap = self.box_iou(mapped, self.search_lock_box)
            candidates.append(
                {
                    "box": mapped,
                    "score": float(scores[index]),
                    "class_id": class_id,
                    "overlap": overlap,
                    "axis_error": self.axis_error_for_box(mapped, width, height),
                }
            )

        if self.search_lock_box is not None:
            # TRACK_ALIGN: ignore the detector's semantic class. The same
            # physical box is followed only by overlap, with no HSV work.
            tracked = [
                item
                for item in candidates
                if item["score"] >= self.args.score
            ]
            tracked.sort(key=lambda item: (item["overlap"], item["score"]), reverse=True)
            if tracked and tracked[0]["overlap"] >= self.args.search_lock_iou:
                candidate = tracked[0]
                self.search_lock_misses = 0
                self.search_lock_box = candidate["box"]
                return {
                    "box": candidate["box"],
                    "name": self.search_lock_name,
                    "display_color": self.search_lock_color,
                    "model_name": self.search_lock_model_name,
                    "detected_color": self.search_lock_detected_color,
                    "color_ratios": dict(self.search_lock_color_ratios),
                    "lock_id": self.search_lock_id,
                    "score": candidate["score"],
                    "z": None,
                    "range": None,
                    "samples": 0,
                }
            self.search_lock_misses += 1
            if self.search_lock_misses < self.args.search_lock_lost_frames:
                return None
            self.get_logger().info(
                "SEARCH target lock lost; returning to YOLO+HSV acquisition"
            )
            self.search_lock_box = None
            self.search_lock_name = ""
            self.search_lock_model_name = ""
            self.search_lock_detected_color = ""
            self.search_lock_color_ratios = {}
            self.search_lock_misses = 0
            self.search_alignment_latch_until = 0.0
            return None

        # ACQUIRE: color-check only the small interiors of YOLO boxes. A
        # light-blue box is displayed as a hazard but can never become a lock.
        if frame is None:
            return None
        verified = []
        for candidate in candidates:
            if candidate["class_id"] == 3:
                continue
            x1, y1, x2, y2 = candidate["box"]
            candidate["model_name"] = CLASS_NAMES[candidate["class_id"]]
            detected_color, color_ratios = classify_box_color(
                frame, x1, y1, x2, y2, candidate["model_name"]
            )
            candidate["detected_color"] = detected_color
            candidate["color_ratios"] = {
                name: float(ratio)
                for name, ratio in color_ratios.items()
            }
            material_id = COLOR_TO_MATERIAL_ID.get(detected_color)
            if material_id is None:
                continue
            if detected_color == "lightblue":
                self.search_color_overlays.append(
                    {"box": candidate["box"], "color": (0, 0, 255)}
                )
                continue
            minimum_score = (
                self.args.search_acquire_score
                if detected_color == "orange"
                else self.args.score
            )
            if candidate["score"] < minimum_score:
                continue
            candidate["name"] = MATERIAL_NAMES[material_id]
            candidate["display_color"] = MATERIAL_COLORS[material_id]
            self.search_color_overlays.append(
                {
                    "box": candidate["box"],
                    "color": candidate["display_color"],
                }
            )
            verified.append(candidate)

        verified.sort(key=lambda item: (item["axis_error"], -item["score"]))
        if verified:
            candidate = verified[0]
            self.search_lock_id += 1
            self.search_lock_box = candidate["box"]
            self.search_lock_name = candidate["name"]
            self.search_lock_color = candidate["display_color"]
            self.search_lock_model_name = candidate["model_name"]
            self.search_lock_detected_color = candidate["detected_color"]
            self.search_lock_color_ratios = dict(candidate["color_ratios"])
            self.search_lock_misses = 0
            self.search_alignment_latch_until = 0.0
            self.get_logger().info(
                f"SEARCH target acquired by YOLO+HSV: {candidate['name']}; "
                "switching to YOLO-only center alignment"
            )
            return {
                "box": candidate["box"],
                "name": candidate["name"],
                "display_color": candidate["display_color"],
                "model_name": candidate["model_name"],
                "detected_color": candidate["detected_color"],
                "color_ratios": dict(candidate["color_ratios"]),
                "lock_id": self.search_lock_id,
                "score": candidate["score"],
                "z": None,
                "range": None,
                "samples": 0,
            }

        return None

    def update_nearest_alignment(self, nearest, frame_shape, now):
        height, width = frame_shape
        if nearest is None:
            if (
                self.args.operation_mode == "search"
                and self.search_lock_box is not None
                and now < self.search_alignment_latch_until
            ):
                result = self.frames.alignment_snapshot()
                result.update(
                    {
                        "state": "aligned",
                        "message": "搜索对准事件已锁存，等待监督程序触发深度",
                        "aligned": True,
                        "operation_mode": "search",
                        "alignment_latched": True,
                    }
                )
                self.add_control_contract(result, now)
                self.frames.update_alignment(result)
                return result
            if (
                self.args.operation_mode == "search"
                and self.search_lock_box is not None
                and 0 < self.search_lock_misses
                <= self.args.search_align_gap_frames
            ):
                # One missing YOLO frame must not erase a valid first center
                # hit. The missing frame itself is never counted as aligned;
                # the next real detection must still confirm the corridor.
                result = {
                    "state": "tracking_gap",
                    "message": "锁定目标短暂丢框，保留一次中心线确认计数",
                    "aligned": False,
                    "operation_mode": "search",
                    "alignment_latched": False,
                }
                self.add_control_contract(result, now)
                self.frames.update_alignment(result)
                return result
            self.aligned_frames = 0
            self.alignment_active = False
            if self.args.operation_mode == "search":
                self.search_alignment_latch_until = 0.0
            self.angle_history.clear()
            self.angle_target_name = None
            waiting_message = (
                "搜索阶段：等待可搬运YOLO目标"
                if self.args.operation_mode == "search"
                else "深度阶段：等待YOLO目标和有效双目深度"
            )
            result = {
                "state": "waiting",
                "message": waiting_message,
                "aligned": False,
                "operation_mode": self.args.operation_mode,
            }
            self.add_control_contract(result, now)
            self.frames.update_alignment(result)
            return result

        x1, y1, x2, y2 = nearest["box"]
        center_x = (x1 + x2) / 2.0
        center_y = (y1 + y2) / 2.0
        center_y_normalized = center_y / float(height)
        left_x = self.line_x_at_y(
            self.center_config["left"], center_y_normalized
        )
        right_x = self.line_x_at_y(
            self.center_config["right"], center_y_normalized
        )
        axis_x_normalized = (left_x + right_x) / 2.0
        axis_x = axis_x_normalized * width
        error_px = center_x - axis_x
        raw_angle_deg = math.degrees(math.atan2(error_px, self.args.fx))
        target_identity = nearest.get("lock_id", nearest["name"])
        if self.angle_target_name != target_identity:
            self.angle_history.clear()
            self.angle_target_name = target_identity
        self.angle_history.append(raw_angle_deg)
        angle_deg = float(np.median(np.asarray(self.angle_history)))
        target_z = nearest.get("z")
        target_range = nearest.get("range")
        lateral_m = (
            float(target_z * math.tan(math.radians(angle_deg)))
            if target_z is not None
            else None
        )
        half_band_px = abs(right_x - left_x) * width / 2.0
        polygon = self.corridor_polygon(width, height).astype(np.float32)
        box_polygon = np.asarray(
            [[x1, y1], [x2, y1], [x2, y2], [x1, y2]],
            dtype=np.float32,
        )
        intersection_area, _ = cv2.intersectConvexConvex(
            polygon, box_polygon
        )
        box_area = max(1.0, float(x2 - x1) * float(y2 - y1))
        box_inside_ratio = min(
            1.0, max(0.0, float(intersection_area) / box_area)
        )
        if self.args.operation_mode == "search":
            left_px, right_px = sorted((left_x * width, right_x * width))
            corridor_axis_x = (left_px + right_px) / 2.0
            base_half_width_px = abs(right_px - left_px) / 2.0

            # The calibrated corridor converges sharply near the distorted top
            # of the raw wide-angle image. Give only that far region a small
            # minimum width, fading the compensation toward the image middle.
            far_weight = float(
                np.clip(
                    1.0
                    - center_y_normalized / self.args.search_far_end_y_ratio,
                    0.0,
                    1.0,
                )
            )
            minimum_half_width_px = (
                self.args.search_far_min_half_width_px * far_weight
            )
            effective_half_width_px = max(
                base_half_width_px,
                minimum_half_width_px,
            )
            center_error_px = center_x - corridor_axis_x
            signed_distance = effective_half_width_px - abs(center_error_px)
            half_band_px = effective_half_width_px
        else:
            signed_distance = cv2.pointPolygonTest(
                polygon, (float(center_x), float(center_y)), True
            )
        if self.args.operation_mode == "search":
            # SEARCH stays YOLO-only, but the full target box must be inside
            # the calibrated corridor before the stop/depth handoff is armed.
            inside = (
                signed_distance >= 0.0
                and box_inside_ratio >= self.args.align_box_inside_ratio
            )
        else:
            inside = (
                signed_distance >= 0.0
                and abs(raw_angle_deg) <= self.args.align_angle_deg
                and box_inside_ratio >= self.args.align_box_inside_ratio
            )

        if inside:
            self.aligned_frames += 1
        elif not (
            self.args.operation_mode == "search"
            and now < self.search_alignment_latch_until
        ):
            self.aligned_frames = 0
            self.alignment_active = False

        if inside and self.aligned_frames >= self.args.align_confirm_frames:
            if not self.alignment_active:
                self.get_logger().warn(
                    f"ALIGNED locked target: {nearest['name']}, "
                    f"mode={self.args.operation_mode}, error={error_px:+.1f}px"
                )
                print("\a", end="", flush=True)
            self.alignment_active = True
            self.last_alignment_log = now
            if self.args.operation_mode == "search":
                self.search_alignment_latch_until = max(
                    self.search_alignment_latch_until,
                    now + self.args.search_align_latch_sec,
                )

        if self.alignment_active:
            state = "aligned"
            if target_range is None:
                message = (
                    f"搜索对准完成，必须停车后切换深度：{nearest['name']}  "
                    f"角度 {raw_angle_deg:+.1f}°  偏差 {error_px:+.1f} px"
                )
            elif self.args.operation_mode == "continuous":
                message = (
                    f"连续深度最近目标：{nearest['name']}  "
                    f"距离 {target_range:.2f} m  角度 {raw_angle_deg:+.1f}°  "
                    f"偏差 {error_px:+.1f} px"
                )
            else:
                message = (
                    f"深度阶段目标：{nearest['name']}  "
                    f"距离 {target_range:.2f} m  角度 {raw_angle_deg:+.1f}°  "
                    f"偏差 {error_px:+.1f} px"
                )
        elif error_px < 0:
            state = "left"
            if self.args.operation_mode == "continuous" and target_range is not None:
                message = (
                    f"最近目标在中轴线左侧：{nearest['name']}  "
                    f"距离 {target_range:.2f} m  角度 {raw_angle_deg:+.1f}°  "
                    f"偏差 {error_px:+.1f} px"
                )
            else:
                message = (
                    f"锁定目标在中轴线左侧：{nearest['name']}  "
                    f"角度 {raw_angle_deg:+.1f}°  偏差 {error_px:+.1f} px"
                )
        else:
            state = "right"
            if self.args.operation_mode == "continuous" and target_range is not None:
                message = (
                    f"最近目标在中轴线右侧：{nearest['name']}  "
                    f"距离 {target_range:.2f} m  角度 {raw_angle_deg:+.1f}°  "
                    f"偏差 {error_px:+.1f} px"
                )
            else:
                message = (
                    f"锁定目标在中轴线右侧：{nearest['name']}  "
                    f"角度 {raw_angle_deg:+.1f}°  偏差 {error_px:+.1f} px"
                )

        result = {
            "state": state,
            "message": message,
            "aligned": bool(self.alignment_active),
            "alignment_latched": bool(
                self.args.operation_mode == "search"
                and now < self.search_alignment_latch_until
            ),
            "operation_mode": self.args.operation_mode,
            "name": nearest["name"],
            "model_name": nearest.get("model_name", ""),
            "detected_color": nearest.get("detected_color", ""),
            "color_ratios": dict(nearest.get("color_ratios", {})),
            "range": float(target_range) if target_range is not None else None,
            "z": float(target_z) if target_z is not None else None,
            "depth_samples": int(nearest.get("samples", 0)),
            "center_x": float(center_x),
            "center_y": float(center_y),
            "axis_x": float(axis_x),
            "error_px": float(error_px),
            "raw_angle_deg": float(raw_angle_deg),
            "angle_deg": float(angle_deg),
            "lateral_m": float(lateral_m) if lateral_m is not None else None,
            "tolerance_px": float(half_band_px),
            "box_inside_ratio": float(box_inside_ratio),
            "angle_tolerance_deg": float(self.args.align_angle_deg),
            "corridor_distance_px": float(signed_distance),
            "confirm_count": int(self.aligned_frames),
        }
        self.add_control_contract(result, now)
        self.frames.update_alignment(result)
        return result

    def on_depth(self, msg):
        try:
            depth = image_to_depth_m(msg)
            with self.depth_lock:
                self.depth_m = depth
                self.depth_time = time.monotonic()
                self.depth_received += 1
        except Exception as exc:
            self.get_logger().error(f"Depth {type(exc).__name__}: {exc}")

    def measure_detection(self, box, frame_shape, now):
        """Map a rotated display box to raw depth and return robust camera range."""
        with self.depth_lock:
            depth = self.depth_m
            depth_age = now - self.depth_time if self.depth_time else float("inf")
        if depth is None or depth_age > self.args.max_depth_age:
            return None
        frame_h, frame_w = frame_shape
        depth_h, depth_w = depth.shape
        x1, y1, x2, y2 = box
        dx1 = int(np.clip(np.floor(x1 * depth_w / frame_w), 0, depth_w - 1))
        dx2 = int(np.clip(np.ceil(x2 * depth_w / frame_w), dx1 + 1, depth_w))
        dy1 = int(np.clip(np.floor(y1 * depth_h / frame_h), 0, depth_h - 1))
        dy2 = int(np.clip(np.ceil(y2 * depth_h / frame_h), dy1 + 1, depth_h))
        raw_x1, raw_x2 = depth_w - dx2, depth_w - dx1
        raw_y1, raw_y2 = depth_h - dy2, depth_h - dy1
        margin_x = int((raw_x2 - raw_x1) * self.args.depth_roi_margin)
        margin_y = int((raw_y2 - raw_y1) * self.args.depth_roi_margin)
        raw_x1, raw_x2 = raw_x1 + margin_x, raw_x2 - margin_x
        raw_y1, raw_y2 = raw_y1 + margin_y, raw_y2 - margin_y
        if raw_x2 <= raw_x1 or raw_y2 <= raw_y1:
            return None
        patch = depth[raw_y1:raw_y2, raw_x1:raw_x2]
        valid = patch[
            np.isfinite(patch)
            & (patch >= self.args.min_depth)
            & (patch <= self.args.max_depth)
        ]
        if valid.size < self.args.min_depth_samples:
            return None
        low, high = np.percentile(valid, [10.0, self.args.foreground_percentile])
        foreground = valid[(valid >= low) & (valid <= high)]
        if foreground.size < self.args.min_depth_samples:
            foreground = valid
        z = float(np.median(foreground))
        raw_u = (raw_x1 + raw_x2 - 1) / 2.0
        raw_v = (raw_y1 + raw_y2 - 1) / 2.0
        x = (raw_u - self.args.cx) * z / self.args.fx
        y = (raw_v - self.args.cy) * z / self.args.fy
        return {
            "z": z,
            "range": math.sqrt(x * x + y * y + z * z),
            "samples": int(foreground.size),
        }

    def on_image(self, msg):
        self.received_frames += 1
        if self.received_frames == 1:
            self.get_logger().info(
                f"First image: encoding={msg.encoding}, "
                f"size={msg.width}x{msg.height}, step={msg.step}, "
                f"bytes={len(msg.data)}"
            )
        with self.image_condition:
            if self.pending_image is not None:
                self.input_dropped += 1
            self.pending_image = msg
            self.image_condition.notify()

    def process_image(self, msg):
        if msg is None:
            return
        now = time.monotonic()
        self.reload_center_config_if_changed(now)
        inference_paused = (
            self.args.operation_mode == "search"
            and bool(self.args.pause_inference_file)
            and os.path.exists(self.args.pause_inference_file)
        )

        try:
            started = time.monotonic()
            fast_nv12 = (
                self.args.operation_mode == "search"
                and msg.encoding.lower() == "nv12"
                and (not self.args.combined or self.args.eye in ("left", "right"))
            )
            if fast_nv12:
                decode_done = started
                render_search_frame = (
                    (
                        self.args.operation_mode == "search"
                        and self.search_lock_box is None
                        and not inference_paused
                    )
                    or (
                        self.args.web_fps >= 0.0
                        and (
                            self.args.web_fps == 0.0
                            or now - self.last_search_render_time
                            >= 1.0 / self.args.web_fps
                        )
                    )
                )
                (
                    frame,
                    model_input,
                    resize_ratio,
                    (pad_x, pad_y),
                    frame_shape,
                ) = (
                    prepare_search_frame(
                        msg.data,
                        msg.width,
                        msg.height,
                        msg.step,
                        self.args.processing_width,
                        self.model_height,
                        self.model_width,
                        self.args.rotate_180,
                        make_bgr=render_search_frame,
                        combined_eye=(self.args.eye if self.args.combined else None),
                        make_model_input=not inference_paused,
                    )
                )
                preprocess_done = time.monotonic()
            else:
                combined = CameraSubscriber.to_bgr(msg)
                frame = np.ascontiguousarray(self.select_eye(combined))
                if (
                    self.args.processing_width > 0
                    and frame.shape[1] != self.args.processing_width
                ):
                    processing_height = int(
                        round(
                            frame.shape[0]
                            * self.args.processing_width
                            / float(frame.shape[1])
                        )
                    )
                    frame = cv2.resize(
                        frame,
                        (self.args.processing_width, processing_height),
                        interpolation=cv2.INTER_AREA,
                    )
                decode_done = time.monotonic()
                resized, resize_ratio, (pad_x, pad_y) = letterbox(
                    frame,
                    (self.model_height, self.model_width),
                )
                model_input = bgr_to_nv12(resized)
                preprocess_done = time.monotonic()
                frame_shape = frame.shape[:2]
                render_search_frame = True
            original_height, original_width = frame_shape
            if inference_paused:
                if not self.inference_pause_logged:
                    self.get_logger().info(
                        "SEARCH BPU paused; raw web preview remains active"
                    )
                    self.inference_pause_logged = True
                if frame is not None:
                    self.draw_vehicle_center(frame, lightweight=True)
                    self.last_search_render_time = now
                    self.queue_jpeg(frame)
                alignment = self.frames.alignment_snapshot()
                alignment.update(
                    {
                        "state": "depth_sampling",
                        "message": "短暂深度测量中，SEARCH推理暂停，预览保持运行",
                        "operation_mode": "search_preview",
                        "inference_paused": True,
                        "jpeg_ms": float(self.jpeg_ms),
                        "received_frames": int(self.received_frames),
                        "completed_frames": int(self.completed_frames),
                        "input_dropped": int(self.input_dropped),
                        "web_dropped": int(self.web_dropped),
                        "fast_nv12": bool(fast_nv12),
                    }
                )
                self.frames.update_alignment(alignment)
                self.last_error = ""
                return
            if self.inference_pause_logged:
                self.get_logger().info("SEARCH BPU resumed")
                self.inference_pause_logged = False
            outputs = self.model.forward(model_input)
            inference_done = time.monotonic()
            decode_score = self.args.score
            if (
                self.args.operation_mode == "search"
                and self.search_lock_box is None
            ):
                decode_score = min(
                    self.args.score, self.args.search_acquire_score
                )
            elif self.args.operation_mode == "continuous":
                # Continuous mode sees the full rectified image. Orange
                # casualty candidates may use the SEARCH acquisition score,
                # but HSV confirmation below remains mandatory.
                decode_score = min(
                    self.args.score, self.args.search_acquire_score
                )
            decode_score = min(decode_score, self.args.safe_zone_score)
            boxes, scores, class_ids = decode_yolov5(
                outputs,
                self.model_width,
                self.model_height,
                decode_score,
            )
            safe_zone_selected = safe_zone_nms(
                boxes,
                scores,
                class_ids,
                self.args.safe_zone_score,
                self.args.nms,
                self.args.max_det,
            )
            safe_zone_observation = self.update_safe_zone_observation(
                safe_zone_selected,
                boxes,
                scores,
                resize_ratio,
                pad_x,
                pad_y,
                frame_shape,
                now,
            )
            if frame is not None:
                self.draw_safe_zone(frame, safe_zone_observation)
            selected = material_agnostic_nms(
                boxes,
                scores,
                class_ids,
                self.args.nms,
                self.args.max_det,
            )

            if self.args.operation_mode == "search":
                target = self.choose_search_target(
                    frame_shape,
                    boxes,
                    scores,
                    class_ids,
                    selected,
                    resize_ratio,
                    pad_x,
                    pad_y,
                    frame,
                )
                alignment = self.update_nearest_alignment(
                    target, (original_height, original_width), now
                )
                if frame is not None:
                    self.draw_vehicle_center(frame, lightweight=True)
                    for overlay in self.search_color_overlays:
                        ox1, oy1, ox2, oy2 = overlay["box"]
                        cv2.rectangle(
                            frame,
                            (ox1, oy1),
                            (ox2, oy2),
                            overlay["color"],
                            2,
                        )
                if target is not None and frame is not None:
                    x1, y1, x2, y2 = target["box"]
                    target_x = int(round((x1 + x2) / 2.0))
                    target_y = int(round((y1 + y2) / 2.0))
                    marker_color = target.get(
                        "display_color", (0, 255, 255)
                    )
                    cv2.rectangle(frame, (x1, y1), (x2, y2), marker_color, 2)
                    cv2.circle(frame, (target_x, target_y), 4, marker_color, -1)
                self.frames.update_targets([])

                completed_now = time.monotonic()
                if self.last_completed_time > 0.0:
                    current_fps = 1.0 / max(
                        completed_now - self.last_completed_time, 1e-6
                    )
                    self.smoothed_fps = (
                        current_fps
                        if self.smoothed_fps == 0.0
                        else self.smoothed_fps * 0.9 + current_fps * 0.1
                    )
                self.last_completed_time = completed_now
                alignment.update(
                    {
                        "fps": float(self.smoothed_fps),
                        "processing_ms": float((completed_now - started) * 1000.0),
                        "decode_ms": float((decode_done - started) * 1000.0),
                        "preprocess_ms": float(
                            (preprocess_done - decode_done) * 1000.0
                        ),
                        "inference_ms": float(
                            (inference_done - preprocess_done) * 1000.0
                        ),
                        "postprocess_ms": float(
                            (completed_now - inference_done) * 1000.0
                        ),
                        "jpeg_ms": float(self.jpeg_ms),
                        "received_frames": int(self.received_frames),
                        "completed_frames": int(self.completed_frames + 1),
                        "input_dropped": int(self.input_dropped),
                        "web_dropped": int(self.web_dropped),
                        "fast_nv12": bool(fast_nv12),
                        "search_stage": (
                            "track_align"
                            if self.search_lock_box is not None
                            else "acquire_color"
                        ),
                    }
                )
                self.frames.update_alignment(alignment)
                if frame is not None:
                    self.last_search_render_time = now
                    self.queue_jpeg(frame)
                self.completed_frames += 1
                if self.completed_frames == 1:
                    self.get_logger().info(
                        f"First inference frame completed; fast_nv12={fast_nv12}"
                    )
                self.last_error = ""
                return

            measured_targets = []
            stereo_targets = []
            search_targets = []
            hazard_targets = []
            detected_model_names = []
            accepted_targets = 0
            hazard_detected = False
            for index in selected:
                box = boxes[index]
                score = float(scores[index])
                class_id = int(class_ids[index])
                class_name = CLASS_NAMES[class_id]
                color = CLASS_COLORS[class_id]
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
                detected_model_names.append(class_name)
                box_width = x2 - x1
                box_height = y2 - y1
                size_px = float(np.sqrt(box_width * box_height))
                detected_color, color_ratios = classify_box_color(
                    frame,
                    x1,
                    y1,
                    x2,
                    y2,
                    class_name,
                )

                material_id = COLOR_TO_MATERIAL_ID.get(detected_color)
                color_accepted = material_id is not None
                detector_eligible = (
                    detected_color != "lightblue" and class_id != 3
                )
                minimum_color_score = (
                    self.args.search_acquire_score
                    if detected_color == "orange"
                    else self.args.score
                )
                color_pickable = (
                    color_accepted
                    and detector_eligible
                    and score >= minimum_color_score
                )
                target_eligible = (
                    color_pickable
                    if self.args.operation_mode == "continuous"
                    else detector_eligible
                )
                if color_accepted:
                    accepted_targets += 1
                    display_name = MATERIAL_NAMES[material_id]
                    color = MATERIAL_COLORS[material_id]
                else:
                    display_name = f"{class_name}_color_unknown"
                    color = (0, 255, 255)

                if detected_color == "lightblue" and class_id != 3:
                    hazard_detected = True
                    display_name = "DANGER_lightblue_cube_NOT_TARGET"
                    hazard_targets.append({"box": (x1, y1, x2, y2)})

                distance_cm = None
                if (
                    color_accepted
                    and target_eligible
                    and self.args.distance_a > 0.0
                    and size_px > 0.0
                ):
                    distance_cm = self.args.distance_a / size_px + self.args.distance_b
                if color_accepted and target_eligible:
                    measured_targets.append(
                        (size_px, distance_cm, score, box_width, box_height)
                    )
                if target_eligible:
                    search_targets.append(
                        {
                            "box": (x1, y1, x2, y2),
                            "name": display_name,
                            "score": score,
                            "size_px": size_px,
                            "z": None,
                            "range": None,
                            "samples": 0,
                        }
                    )
                if self.args.operation_mode in ("depth", "continuous"):
                    stereo_measurement = self.measure_detection(
                        (x1, y1, x2, y2),
                        (original_height, original_width),
                        now,
                    )
                    if stereo_measurement is not None and target_eligible:
                        stereo_targets.append(
                            {
                                "box": (x1, y1, x2, y2),
                                "name": display_name,
                                # Rectification changes HSV statistics.  In a
                                # triggered DEPTH burst, SEARCH has already
                                # validated the material colour and identity,
                                # so match its lock against the model class.
                                # target_eligible still rejects light-blue
                                # hazards and the hazard model class above.
                                "model_name": class_name,
                                "score": score,
                                **stereo_measurement,
                            }
                        )
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)

            self.draw_vehicle_center(frame)

            if self.args.operation_mode == "search":
                # Without depth, the largest eligible box is the most useful
                # nearest-target proxy. The depth phase will verify real range.
                search_targets = filter_targets_by_name_prefix(
                    search_targets,
                    self.args.target_name_prefix,
                )
                search_targets.sort(key=lambda item: item["size_px"], reverse=True)
                nearest_targets = search_targets[:1]
            elif self.args.operation_mode == "continuous":
                # Continuous mode keeps StereoNet and YOLO active together and
                # selects by measured range across the full rectified image.
                nearest_targets = select_nearest_valid_targets(
                    stereo_targets,
                    self.args.depth_targets,
                )
                centered_hazard = False
            else:
                target_lock_required = bool(self.args.expected_target_file)
                expected_target = load_expected_target(
                    self.args.expected_target_file,
                    self.args.expected_target_max_age,
                    now,
                )
                target_lock_match_count = 0
                if target_lock_required:
                    # SEARCH already established the vehicle-center alignment.
                    # DEPTH re-detects only to obtain the rectified ROI and must
                    # return the same material identity. Multiple same-name
                    # candidates are ambiguous and therefore fail closed.
                    for target in stereo_targets:
                        target["center_inside_corridor"] = (
                            self.box_center_inside_corridor(
                                target["box"],
                                original_width,
                                original_height,
                            )
                        )
                        target["axis_error_px"] = self.axis_error_for_box(
                            target["box"],
                            original_width,
                            original_height,
                        )
                    locked_target, target_lock_match_count = (
                        select_locked_depth_target(
                            stereo_targets,
                            expected_target,
                        )
                    )
                    nearest_targets = (
                        [locked_target] if locked_target is not None else []
                    )
                    centered_hazard = False
                else:
                    # Standalone DEPTH mode retains its original hand-calibrated
                    # corridor behavior when no SEARCH target lock was supplied.
                    centered_hazard = any(
                        self.box_center_inside_corridor(
                            target["box"], original_width, original_height
                        )
                        for target in hazard_targets
                    )
                    centered_stereo_targets = [
                        target
                        for target in stereo_targets
                        if self.box_center_inside_corridor(
                            target["box"], original_width, original_height
                        )
                    ]
                    centered_stereo_targets.sort(
                        key=lambda item: item["range"]
                    )
                    nearest_targets = centered_stereo_targets[
                        : min(1, self.args.depth_targets)
                    ]
            nearest = nearest_targets[0] if nearest_targets else None
            alignment = self.update_nearest_alignment(
                nearest,
                (original_height, original_width),
                now,
            )
            if (
                self.args.operation_mode == "depth"
                and target_lock_required
            ):
                alignment.update(
                    {
                        "target_lock_required": True,
                        "target_lock_matched": nearest is not None,
                        "target_lock_match_count": target_lock_match_count,
                        "expected_target_name": (
                            expected_target["name"]
                            if expected_target is not None
                            else None
                        ),
                        "target_lock_sequence": (
                            expected_target["observation_sequence"]
                            if expected_target is not None
                            else None
                        ),
                        "detected_model_names": detected_model_names,
                        "depth_candidate_model_names": [
                            target.get("model_name")
                            for target in stereo_targets
                        ],
                        "depth_candidates": [
                            {
                                "model_name": target.get("model_name"),
                                "box": list(target.get("box", ())),
                                "range": target.get("range"),
                                "axis_error_px": target.get("axis_error_px"),
                                "center_inside_corridor": target.get(
                                    "center_inside_corridor"
                                ),
                            }
                            for target in stereo_targets
                        ],
                    }
                )
                if nearest is None:
                    alignment["message"] = (
                        "深度阶段：等待唯一且身份一致的SEARCH锁定目标"
                    )
                self.frames.update_alignment(alignment)
            if self.args.operation_mode == "depth" and centered_hazard:
                nearest_targets = []
                nearest = None
                alignment.update(
                    {
                        "state": "hazard_rejected",
                        "message": "深度确认拒绝：中轴区域为浅蓝危险物，返回搜索",
                        "aligned": False,
                        "hazard_detected": True,
                    }
                )
                self.frames.update_alignment(alignment)

            if nearest is not None:
                x1, y1, x2, y2 = nearest["box"]
                target_x = int(round((x1 + x2) / 2.0))
                target_y = int(round((y1 + y2) / 2.0))
                axis_x = int(round(alignment["axis_x"]))
                marker_color = (
                    (0, 255, 0) if alignment["aligned"] else (0, 255, 255)
                )
                cv2.line(
                    frame,
                    (axis_x, target_y),
                    (target_x, target_y),
                    marker_color,
                    2,
                    cv2.LINE_AA,
                )
                cv2.circle(
                    frame,
                    (target_x, target_y),
                    7,
                    marker_color,
                    thickness=-1,
                    lineType=cv2.LINE_AA,
                )
                cv2.rectangle(frame, (x1, y1), (x2, y2), marker_color, 3)

            for rank, target in enumerate(nearest_targets, start=1):
                x1, y1, _x2, y2 = target["box"]
                label = (
                    f"#{rank} SEARCH"
                    if target["range"] is None
                    else f"#{rank} {target['range']:.2f}m"
                )
                text_y = y1 - 4 if y1 >= 16 else min(original_height - 4, y2 + 13)
                # A thin black outline keeps the small label readable without
                # covering the scene with a solid background rectangle.
                cv2.putText(
                    frame,
                    label,
                    (x1, text_y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.38,
                    (0, 0, 0),
                    2,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    frame,
                    label,
                    (x1, text_y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.38,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )

            if alignment["aligned"]:
                cv2.rectangle(
                    frame,
                    (0, 0),
                    (original_width, 58),
                    (0, 145, 45),
                    thickness=-1,
                )
                cv2.putText(
                    frame,
                    "ALIGNED: NEAREST TARGET ON VEHICLE CENTERLINE",
                    (14, 39),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.72,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
            self.frames.update_targets(
                [
                    {
                        "rank": rank,
                        "name": target["name"],
                        "z": target["z"],
                        "range": target["range"],
                        "samples": target["samples"],
                    }
                    for rank, target in enumerate(
                        nearest_targets, start=1
                    )
                ]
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
                        if now - self.last_alert_log >= 1.0:
                            self.get_logger().warn(
                                f"Target too close: {stable_distance:.1f} cm "
                                f"(threshold {self.args.near_cm:.1f} cm)"
                            )
                            self.last_alert_log = now

            elapsed = max(time.monotonic() - started, 1e-6)
            completed_now = time.monotonic()
            if self.last_completed_time > 0.0:
                current_fps = 1.0 / max(
                    completed_now - self.last_completed_time, 1e-6
                )
                self.smoothed_fps = (
                    current_fps
                    if self.smoothed_fps == 0.0
                    else self.smoothed_fps * 0.9 + current_fps * 0.1
                )
            self.last_completed_time = completed_now
            processing_ms = elapsed * 1000.0
            alignment["fps"] = float(self.smoothed_fps)
            alignment["processing_ms"] = float(processing_ms)
            alignment["decode_ms"] = float((decode_done - started) * 1000.0)
            alignment["preprocess_ms"] = float(
                (preprocess_done - decode_done) * 1000.0
            )
            alignment["inference_ms"] = float(
                (inference_done - preprocess_done) * 1000.0
            )
            alignment["postprocess_ms"] = float(
                (completed_now - inference_done) * 1000.0
            )
            alignment["jpeg_ms"] = float(self.jpeg_ms)
            alignment["received_frames"] = int(self.received_frames)
            alignment["completed_frames"] = int(self.completed_frames + 1)
            alignment["input_dropped"] = int(self.input_dropped)
            alignment["web_dropped"] = int(self.web_dropped)
            self.frames.update_alignment(alignment)
            self.queue_jpeg(frame)
            self.completed_frames += 1
            if self.completed_frames == 1:
                self.get_logger().info("First inference frame completed")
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
    parser.add_argument(
        "--operation-mode",
        choices=("search", "depth", "continuous"),
        default="depth",
    )
    parser.add_argument("--topic", default="/StereoNetNode/rectified_image")
    parser.add_argument("--depth-topic", default="/StereoNetNode/stereonet_depth")
    parser.add_argument("--expected-target-file", default="")
    parser.add_argument("--expected-target-max-age", type=float, default=10.0)
    parser.add_argument(
        "--model",
        default=(
            "/home/sunrise/gs132_web/models/"
            "competition_four_classes_yolov5s_v1_640x640_nv12.bin"
        ),
    )
    parser.add_argument("--eye", choices=("left", "right", "both"), default="left")
    parser.add_argument(
        "--combined",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="split a vertically combined dual-camera topic before inference",
    )
    parser.add_argument(
        "--rotate-180",
        action=argparse.BooleanOptionalAction,
        default=True,
    )
    parser.add_argument("--qos", choices=("reliable", "sensor"), default="reliable")
    parser.add_argument("--score", type=float, default=0.25)
    parser.add_argument(
        "--target-name-prefix",
        default=os.environ.get("RESCUE_TARGET_NAME_PREFIX", ""),
        help=(
            "optional material-name prefix allowed into SEARCH selection; "
            "empty keeps the competition-wide default"
        ),
    )
    parser.add_argument(
        "--search-acquire-score",
        type=float,
        default=0.12,
        help="lower YOLO score allowed only for orange HSV-confirmed acquisition",
    )
    parser.add_argument("--search-lock-iou", type=float, default=0.15)
    parser.add_argument("--search-lock-lost-frames", type=int, default=3)
    parser.add_argument("--search-align-gap-frames", type=int, default=1)
    parser.add_argument("--search-align-latch-sec", type=float, default=0.6)
    parser.add_argument(
        "--search-far-end-y-ratio",
        type=float,
        default=0.30,
        help="SEARCH top-image ratio over which the far corridor is widened",
    )
    parser.add_argument(
        "--search-far-min-half-width-px",
        type=float,
        default=12.0,
        help="minimum SEARCH corridor half-width at the top of the processed image",
    )
    parser.add_argument("--nms", type=float, default=0.45)
    parser.add_argument("--max-det", type=int, default=20)
    parser.add_argument("--safe-zone-score", type=float, default=0.25)
    parser.add_argument("--safe-zone-confirm-frames", type=int, default=3)
    parser.add_argument("--safe-zone-lost-frames", type=int, default=5)
    parser.add_argument("--safe-zone-track-iou", type=float, default=0.30)
    parser.add_argument(
        "--safe-zone-material-side",
        choices=("unconfigured", "left", "right"),
        default="left",
        help="material-zone side when facing the safe-zone entrance",
    )
    parser.add_argument("--safe-zone-divider-x-ratio", type=float, default=0.50)
    parser.add_argument("--max-fps", type=float, default=15.0)
    parser.add_argument(
        "--processing-width",
        type=int,
        default=0,
        help=(
            "resize the selected eye to this width before YOLO, color checks "
            "and drawing; 0 keeps the source size"
        ),
    )
    parser.add_argument("--depth-targets", type=int, default=2)
    parser.add_argument("--min-depth", type=float, default=0.12)
    parser.add_argument("--max-depth", type=float, default=4.0)
    parser.add_argument("--max-depth-age", type=float, default=0.6)
    parser.add_argument("--depth-roi-margin", type=float, default=0.18)
    parser.add_argument("--foreground-percentile", type=float, default=45.0)
    parser.add_argument("--min-depth-samples", type=int, default=12)
    parser.add_argument(
        "--center-config",
        default="/home/sunrise/gs132_web/vehicle_center_range_config.json",
    )
    parser.add_argument("--align-confirm-frames", type=int, default=2)
    parser.add_argument(
        "--align-box-inside-ratio",
        type=float,
        default=0.90,
        help="minimum fraction of the target box inside the vehicle corridor",
    )
    parser.add_argument("--align-angle-deg", type=float, default=2.0)
    parser.add_argument("--angle-window", type=int, default=5)
    parser.add_argument("--fx", type=float, default=234.5592382)
    parser.add_argument("--fy", type=float, default=234.5592382)
    parser.add_argument("--cx", type=float, default=321.7507877)
    parser.add_argument("--cy", type=float, default=175.5910811)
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
    parser.add_argument("--web-fps", type=float, default=10.0)
    parser.add_argument(
        "--pause-inference-file",
        default="",
        help=(
            "SEARCH only: while this file exists, skip YOLO/BPU inference but "
            "continue publishing the latest raw-camera web preview"
        ),
    )
    parser.add_argument(
        "--external-depth-result-file",
        default="",
        help="optional JSON snapshot exposed to the persistent SEARCH page",
    )
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8085)
    return parser.parse_args()


def main():
    args = parse_args()
    if not 0.0 <= args.score <= 1.0:
        raise ValueError("--score must be between 0 and 1")
    if not 0.0 <= args.search_acquire_score <= args.score:
        raise ValueError("--search-acquire-score must be between 0 and --score")
    if not 0.0 < args.search_lock_iou <= 1.0:
        raise ValueError("--search-lock-iou must be in (0, 1]")
    if args.search_lock_lost_frames < 1:
        raise ValueError("--search-lock-lost-frames must be positive")
    if not 0 <= args.search_align_gap_frames < args.search_lock_lost_frames:
        raise ValueError(
            "--search-align-gap-frames must be smaller than lock-lost-frames"
        )
    if not 0.2 <= args.search_align_latch_sec <= 2.0:
        raise ValueError("--search-align-latch-sec must be in [0.2, 2.0]")
    if not 0.0 < args.search_far_end_y_ratio <= 1.0:
        raise ValueError("--search-far-end-y-ratio must be in (0.0, 1.0]")
    if args.search_far_min_half_width_px < 0.0:
        raise ValueError("--search-far-min-half-width-px must be non-negative")
    if not 0.0 <= args.nms <= 1.0:
        raise ValueError("--nms must be between 0 and 1")
    if args.max_det < 1:
        raise ValueError("--max-det must be at least 1")
    if not 0.0 < args.safe_zone_score <= 1.0:
        raise ValueError("--safe-zone-score must be in (0, 1]")
    if args.safe_zone_confirm_frames < 1:
        raise ValueError("--safe-zone-confirm-frames must be positive")
    if args.safe_zone_lost_frames < 0:
        raise ValueError("--safe-zone-lost-frames must be non-negative")
    if not 0.0 < args.safe_zone_track_iou <= 1.0:
        raise ValueError("--safe-zone-track-iou must be in (0, 1]")
    if not 0.20 <= args.safe_zone_divider_x_ratio <= 0.80:
        raise ValueError("--safe-zone-divider-x-ratio must be in [0.20, 0.80]")
    if args.processing_width < 0:
        raise ValueError("--processing-width must be non-negative")
    if args.distance_window < 1 or args.alert_confirm_frames < 1:
        raise ValueError("distance window and alert confirmation must be positive")
    if args.alert_confirm_frames > args.distance_window:
        raise ValueError("alert confirmation cannot exceed distance window")
    if not 0.0 < args.near_cm <= 400.0 or args.clear_margin_cm < 0.0:
        raise ValueError("distance thresholds are invalid")
    if not 1 <= args.depth_targets <= 5:
        raise ValueError("--depth-targets must be between 1 and 5")
    if args.expected_target_max_age <= 0.0:
        raise ValueError("--expected-target-max-age must be positive")
    if not 0.0 <= args.depth_roi_margin < 0.45:
        raise ValueError("--depth-roi-margin must be in [0, 0.45)")
    if not 20.0 <= args.foreground_percentile <= 80.0:
        raise ValueError("--foreground-percentile must be between 20 and 80")
    if args.align_confirm_frames < 1:
        raise ValueError("--align-confirm-frames must be at least 1")
    if not 0.0 < args.align_box_inside_ratio <= 1.0:
        raise ValueError("--align-box-inside-ratio must be in (0.0, 1.0]")
    if not 0.0 < args.align_angle_deg <= 30.0:
        raise ValueError("--align-angle-deg must be in (0.0, 30.0]")
    if not 1 <= args.angle_window <= 30:
        raise ValueError("--angle-window must be between 1 and 30")
    if args.max_fps < 0.0 or args.web_fps < -1.0:
        raise ValueError("--max-fps must be non-negative; --web-fps may be -1")

    frames = DistanceFrameStore()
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
    node = None
    spin_thread = None
    server = None
    rclpy.init()
    try:
        node = Yolov5CameraNode(args, frames)
        if not rclpy.ok():
            print("ROS shutdown requested while the vision node was starting.")
            return
        spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin_thread.start()
        server = ReusableThreadingHTTPServer(
            (args.host, args.port),
            make_clean_handler(frames, PAGE, args.external_depth_result_file),
        )
    except Exception:
        # rclpy's default signal handler invalidates the context immediately.
        # If the supervisor is stopping us during a slow BPU model load, leave
        # quietly instead of continuing into create_subscription() and printing
        # a misleading RCLError traceback.
        if not rclpy.ok():
            print("ROS shutdown requested while the vision node was starting.")
            return
        raise

    def stop(_signum=None, _frame=None):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f"Open http://<RDK-IP>:{args.port}")
    try:
        server.serve_forever()
    finally:
        if server is not None:
            server.server_close()
        if node is not None:
            node.stop_workers()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if spin_thread is not None:
            spin_thread.join(timeout=2)


if __name__ == "__main__":
    main()
