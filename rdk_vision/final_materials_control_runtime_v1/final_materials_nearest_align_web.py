#!/usr/bin/env python3
"""Run the final four-material YOLO model through the proven control contract.

This is a separate entry point.  It intentionally reuses the existing
SEARCH/DEPTH, center-corridor and StereoNet implementation, but replaces the
old YOLO+HSV material decision with the final model's four direct classes.
The existing program remains unchanged and is therefore still available for
rollback.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

from search_performance import PreviewLimitedPreprocessor, make_identity_resize_fast_path
from search_target_tracking import (
    choose_locked_candidate,
    filter_acquisition_candidates,
)


CLASS_NAMES = (
    "ordinary_green_cube",
    "core_black_triangular_pyramid",
    "hazard_lightblue_cube",
    "casualty_orange_cuboid",
)

# OpenCV uses BGR only for drawing.  These colours do not participate in
# classification.
CLASS_COLORS = (
    (0, 220, 0),
    (0, 215, 255),
    (255, 200, 0),
    (0, 80, 255),
)

MODEL_NAME_TO_COMPATIBILITY_COLOR = {
    "ordinary_green_cube": "green",
    "core_black_triangular_pyramid": "black",
    "hazard_lightblue_cube": "lightblue",
    "casualty_orange_cuboid": "orange",
}


def find_base_runtime() -> Path:
    """Find the existing, field-tested alignment implementation."""
    configured = os.environ.get("RESCUE_BASE_VISION_DIR", "").strip()
    candidates = []
    if configured:
        candidates.append(Path(configured).expanduser())
    candidates.extend(
        (
            Path(__file__).resolve().parents[1] / "materials_alignment",
            Path("/home/sunrise/gs132_web"),
        )
    )
    for candidate in candidates:
        required = candidate / "ordinary_core_nearest_align_web.py"
        if required.is_file():
            return candidate.resolve()
    searched = ", ".join(str(path) for path in candidates)
    raise FileNotFoundError(
        "existing alignment runtime was not found; searched: " + searched
    )


BASE_RUNTIME = find_base_runtime()
if str(BASE_RUNTIME) not in sys.path:
    sys.path.insert(0, str(BASE_RUNTIME))

import ordinary_core_nearest_align_web as base  # noqa: E402


def direct_yolo_classification(
    _frame, _x1, _y1, _x2, _y2, model_name=""
):
    """Return the YOLO class directly; never inspect image colour pixels.

    ``detected_color`` and ``color_ratios`` remain in alignment.json only for
    compatibility with existing diagnostics.  They are derived from the
    model class and are not HSV measurements.
    """
    compatibility_color = MODEL_NAME_TO_COMPATIBILITY_COLOR.get(
        str(model_name), "unknown"
    )
    ratios = {
        "green": 0.0,
        "black": 0.0,
        "lightblue": 0.0,
        "orange": 0.0,
    }
    if compatibility_color in ratios:
        ratios[compatibility_color] = 1.0
    return compatibility_color, ratios


def classwise_material_nms(
    boxes, scores, class_ids, threshold, max_detections
):
    """Keep all four model classes and suppress boxes per class."""
    return base.classwise_nms(
        boxes, scores, class_ids, threshold, max_detections
    )


def no_safe_zone_detections(
    _boxes,
    _scores,
    _class_ids,
    _score_threshold,
    _nms_threshold,
    _max_detections,
):
    """The final material model has no safe-zone class."""
    return base.np.empty(0, dtype=base.np.int64)


def compatibility_color_for_model(model_name: str) -> str:
    return MODEL_NAME_TO_COMPATIBILITY_COLOR.get(model_name, "unknown")


def display_alignment_state(result, target_visible):
    """网页反映当前框的位置；控制握手的短时锁存不当作实际对准。"""
    if result.get("state") == "hazard_rejected":
        return "hazard_rejected"
    if not target_visible:
        return "search"
    coverage = float(result.get("box_inside_ratio", 0.0))
    required = max(0.90, float(result.get("required_box_inside_ratio", 0.90)))
    confirmed = int(result.get("confirm_count", 0)) >= 2
    center_inside = float(result.get("corridor_distance_px", -1.0)) >= 0.0
    if result.get("aligned") is True and confirmed and center_inside and coverage >= required:
        return "aligned"
    return "search"


def build_status_page(page):
    """保留现有预览与诊断，把用户状态和内部SEARCH模式分开显示。"""
    text = page.decode("utf-8")
    old = "const e=document.getElementById('alignment');e.className=a.state||'';e.textContent=a.message||'等待目标和深度数据';"
    new = """const e=document.getElementById('alignment');
    const display=a.display_state||'search';
    e.className=display;
    if(a.inference_paused){e.className='';e.textContent='测深中 · SEARCH暂停，等待新画面确认';}
    else if(display==='aligned'){e.textContent='已对准 · 目标位于中心区域';}
    else if(display==='hazard_rejected'){e.textContent='危险物 · 停止对准';}
    else{e.textContent='SEARCH · '+(a.message||'等待目标');}"""
    if old not in text:
        raise RuntimeError("基础网页状态结构已改变，请检查新视觉页面适配")
    text = text.replace(old, new)
    text = text.replace("框内覆盖率只作观察，不参与判定", "目标框覆盖率至少90%，连续两帧确认后显示已对准")
    text = text.replace("模式 ${a.operation_mode||'--'}，阶段 ${a.search_stage||'--'}", "内部处理 ${a.operation_mode||'--'}")
    return text.encode("utf-8")


class FinalMaterialsYolov5CameraNode(base.Yolov5CameraNode):
    """Use direct model classes while preserving the proven control outputs."""

    def __init__(self, args, frames):
        self.search_debug_detections = []
        self.search_centered_hazard = False
        # Install before the inherited constructor starts its worker threads.
        # DEPTH is a separate process and keeps its original preprocessing.
        if args.operation_mode == "search":
            base.prepare_search_frame = PreviewLimitedPreprocessor(
                base.prepare_search_frame, args.web_fps
            )
            import search_nv12
            search_nv12.resize_nv12 = make_identity_resize_fast_path(
                search_nv12.resize_nv12, base.np
            )
        super().__init__(args, frames)
        self.get_logger().info(
            "Final material schema: 0=ordinary, 1=important/core, "
            "2=hazard, 3=casualty; classification_source=yolo; no HSV remap"
        )

    def update_safe_zone_observation(self, *args, **kwargs):
        """Publish an explicit unavailable state instead of a false result."""
        observation = {
            "state": "unavailable",
            "message": "新四物资模型不包含安全区；请使用独立安全区模型",
            "detected": False,
            "stable": False,
            "available": False,
            "classification_source": "separate_model_required",
            "operation_mode": self.args.operation_mode,
        }
        self.frames.update_safe_zone(observation)
        return observation

    @staticmethod
    def draw_safe_zone(_frame, _observation):
        """No safe-zone graphics are derived from the material model."""

    def _reset_search_lock(self):
        self.search_lock_box = None
        self.search_lock_name = ""
        self.search_lock_model_name = ""
        self.search_lock_detected_color = ""
        self.search_lock_color_ratios = {}
        self.search_lock_misses = 0
        self.search_alignment_latch_until = 0.0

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
        _frame,
    ):
        """Acquire and track SEARCH targets using YOLO classes only."""
        height, width = frame_shape
        candidates = []
        self.search_color_overlays = []
        self.search_debug_detections = []
        self.search_centered_hazard = False

        for index in selected:
            class_id = int(class_ids[index])
            if class_id < 0 or class_id >= len(CLASS_NAMES):
                continue
            score = float(scores[index])
            if score < self.args.score:
                continue
            box = boxes[index]
            mapped = (
                int(base.np.clip((box[0] - pad_x) / resize_ratio, 0, width - 1)),
                int(base.np.clip((box[1] - pad_y) / resize_ratio, 0, height - 1)),
                int(base.np.clip((box[2] - pad_x) / resize_ratio, 0, width - 1)),
                int(base.np.clip((box[3] - pad_y) / resize_ratio, 0, height - 1)),
            )
            if mapped[2] <= mapped[0] or mapped[3] <= mapped[1]:
                continue

            model_name = CLASS_NAMES[class_id]
            display_color = CLASS_COLORS[class_id]
            compatibility_color = compatibility_color_for_model(model_name)
            centered = self.box_center_inside_corridor(
                mapped, width, height
            )
            candidate = {
                "box": mapped,
                "score": score,
                "class_id": class_id,
                "model_name": model_name,
                "name": model_name,
                "display_color": display_color,
                "detected_color": compatibility_color,
                "color_ratios": direct_yolo_classification(
                    None, 0, 0, 0, 0, model_name
                )[1],
                "overlap": self.box_iou(mapped, self.search_lock_box),
                "axis_error": self.axis_error_for_box(mapped, width, height),
                "center_inside_corridor": centered,
            }
            candidates.append(candidate)
            self.search_color_overlays.append(
                {"box": mapped, "color": display_color}
            )
            self.search_debug_detections.append(
                {
                    "name": model_name,
                    "class_id": class_id,
                    "score": score,
                    "box": list(mapped),
                    "center_inside_corridor": bool(centered),
                }
            )
            if class_id == 2 and centered:
                self.search_centered_hazard = True

        if self.search_centered_hazard:
            return None

        if self.search_lock_box is not None:
            tracked = [
                item
                for item in candidates
                if item["model_name"] == self.search_lock_model_name
                and item["score"] >= self.args.score
            ]
            candidate, match_reason = choose_locked_candidate(
                tracked, self.search_lock_box, self.args.search_lock_iou
            )
            if candidate is not None:
                self.search_lock_misses = 0
                self.search_lock_box = candidate["box"]
                if match_reason == "center_motion":
                    self.get_logger().debug(
                        "SEARCH lock continued by bounded center motion"
                    )
                return {
                    **candidate,
                    "lock_id": self.search_lock_id,
                    "z": None,
                    "range": None,
                    "samples": 0,
                }
            self.search_lock_misses += 1
            if self.search_lock_misses < self.args.search_lock_lost_frames:
                return None
            self.get_logger().info(
                "SEARCH YOLO target lock lost; returning to direct acquisition"
            )
            self._reset_search_lock()
            return None

        eligible = filter_acquisition_candidates(
            candidates, self.args.target_name_prefix
        )

        eligible.sort(key=lambda item: (item["axis_error"], -item["score"]))
        if not eligible:
            return None

        candidate = eligible[0]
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
            "SEARCH target acquired directly from YOLO: "
            + candidate["name"]
        )
        return {
            **candidate,
            "lock_id": self.search_lock_id,
            "z": None,
            "range": None,
            "samples": 0,
        }

    def update_nearest_alignment(self, nearest, frame_shape, now):
        if (
            self.args.operation_mode == "search"
            and self.search_centered_hazard
        ):
            self.aligned_frames = 0
            self.alignment_active = False
            self.search_alignment_latch_until = 0.0
            self.angle_history.clear()
            self.angle_target_name = None
            result = {
                "state": "hazard_rejected",
                "message": "搜索中轴区域检测到浅蓝危险物，禁止进入逼近",
                "aligned": False,
                "hazard_detected": True,
                "operation_mode": "search",
            }
            self.add_control_contract(result, now)
        else:
            result = super().update_nearest_alignment(
                nearest, frame_shape, now
            )

        result["display_state"] = display_alignment_state(result, nearest is not None)
        result.update(
            {
                "classification_source": "yolo",
                "model_schema": "final_materials_v1",
                "score_threshold": float(self.args.score),
                "detections": list(self.search_debug_detections)
                if self.args.operation_mode == "search"
                else [],
            }
        )
        self.frames.update_alignment(result)
        return result


def install_final_material_backend():
    """Patch only the detector semantics used by the inherited pipeline."""
    base.CLASS_NAMES = CLASS_NAMES
    base.CLASS_COLORS = CLASS_COLORS
    base.MATERIAL_NAMES = CLASS_NAMES
    base.MATERIAL_COLORS = CLASS_COLORS
    base.NUM_CLASSES = len(CLASS_NAMES)
    base.HEAD_CHANNELS = 3 * (5 + base.NUM_CLASSES)
    base.classify_box_color = direct_yolo_classification
    base.material_agnostic_nms = classwise_material_nms
    base.safe_zone_nms = no_safe_zone_detections
    base.Yolov5CameraNode = FinalMaterialsYolov5CameraNode


def main():
    install_final_material_backend()
    base.PAGE = build_status_page(base.PAGE)
    base.main()


if __name__ == "__main__":
    main()
