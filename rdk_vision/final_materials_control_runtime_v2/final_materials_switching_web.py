#!/usr/bin/env python3
"""Resident YOLO/web entry for physically single-eye SEARCH."""

import os
from pathlib import Path
import sys
import time

from frame_policy import frame_is_fresh, paused_observation

PREVIOUS = Path(__file__).resolve().parents[1] / "final_materials_control_runtime_v1"
sys.path.insert(0, str(PREVIOUS))
import final_materials_nearest_align_web as previous

base = previous.base


class SwitchingNode(previous.FinalMaterialsYolov5CameraNode):
    def __init__(self, args, frames):
        self.camera_epoch_path = Path(os.environ["CAMERA_EPOCH_FILE"])
        self.camera_epoch = None
        self.last_camera_stamp = 0.0
        super().__init__(args, frames)

    def process_image(self, message):
        if self.args.operation_mode != "search":
            return super().process_image(message)
        # This runs in the single inference worker, not the ROS receive thread.
        # Reset the lock only here so it cannot race with target selection.
        if os.path.exists(self.args.pause_inference_file):
            return
        try:
            epoch = float(self.camera_epoch_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return
        if not frame_is_fresh(message, epoch, time.time(), last_stamp=self.last_camera_stamp):
            return
        if epoch != self.camera_epoch:
            self._reset_search_lock()
            self.aligned_frames = 0
            self.alignment_active = False
            self.angle_history.clear()
            self.angle_target_name = None
            self.camera_epoch = epoch
        self.last_camera_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        return super().process_image(message)


class SwitchingFrames:
    """HTTP-only view; never overwrites a worker's measured timestamp/sequence."""
    def __init__(self, frames, pause_file):
        self.frames = frames
        self.pause_file = pause_file

    def __getattr__(self, name):
        return getattr(self.frames, name)

    def alignment_snapshot(self):
        observation = self.frames.alignment_snapshot()
        if self.pause_file and os.path.exists(self.pause_file):
            return paused_observation(observation)
        return observation


def main():
    previous.install_final_material_backend()
    base.Yolov5CameraNode = SwitchingNode
    base.PAGE = previous.build_status_page(base.PAGE)
    original_handler = base.make_clean_handler

    def make_handler(frames, page, depth_result_file=""):
        # DEPTH has its own port and must not be hidden by the SEARCH pause.
        pause = os.environ.get("SEARCH_PAUSE_FILE", "") if depth_result_file else ""
        return original_handler(SwitchingFrames(frames, pause), page, depth_result_file)

    base.make_clean_handler = make_handler
    base.main()


if __name__ == "__main__":
    main()
