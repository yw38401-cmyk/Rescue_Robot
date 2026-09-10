#!/usr/bin/env python3
"""v3 SEARCH fast paths and stage profiling, inheriting v2 camera safety."""

import os
from pathlib import Path
import sys
import time

import fast_search_math as fast

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "final_materials_control_runtime_v2"))
import final_materials_switching_web as switching

base = switching.base


class FastSearchNode(switching.SwitchingNode):
    def __init__(self, args, frames):
        self.search_timings = {}
        self.input_messages = 0
        self.duplicate_stamps = 0
        self.last_input_stamp = None
        if args.operation_mode == "search":
            # OpenCV internal parallelism can cost more than it saves for small
            # NV12 planes. Keep overrideable for an on-board A/B test.
            threads = int(os.environ.get("SEARCH_CV_THREADS", "1"))
            if threads < 0:
                raise ValueError("SEARCH_CV_THREADS must be nonnegative")
            base.cv2.setNumThreads(threads)
            base.decode_yolov5 = self.timed("yolo_decode_ms", fast.decode_yolov5)
            base.nms = fast.nms
            base.material_agnostic_nms = self.timed("nms_ms", base.material_agnostic_nms)
        super().__init__(args, frames)

    def timed(self, name, function):
        def run(*args, **kwargs):
            started = time.monotonic()
            result = function(*args, **kwargs)
            self.search_timings[name] = (time.monotonic() - started) * 1000
            return result
        return run

    def on_image(self, message):
        # Diagnostics only: keep v2 freshness/queue behavior unchanged.
        self.input_messages += 1
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp == self.last_input_stamp:
            self.duplicate_stamps += 1
        self.last_input_stamp = stamp
        super().on_image(message)

    def choose_search_target(self, *args, **kwargs):
        return self.timed("target_select_ms", super().choose_search_target)(*args, **kwargs)

    def update_nearest_alignment(self, *args, **kwargs):
        return self.timed("alignment_ms", super().update_nearest_alignment)(*args, **kwargs)

    def process_image(self, message):
        completed_before = self.completed_frames
        super().process_image(message)
        if self.args.operation_mode == "search" and self.completed_frames > completed_before:
            observation = self.frames.alignment_snapshot()
            observation.update(self.search_timings)
            observation.update(input_messages=self.input_messages,
                               duplicate_stamps=self.duplicate_stamps,
                               performance_version="search_v3")
            self.frames.update_alignment(observation)


def main():
    # v2 main installs this class after installing v1's four-class backend.
    switching.SwitchingNode = FastSearchNode
    switching.main()


if __name__ == "__main__":
    main()
