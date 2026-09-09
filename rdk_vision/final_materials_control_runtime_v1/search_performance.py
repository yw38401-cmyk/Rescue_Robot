"""SEARCH-only preprocessing policy; no target or motion decisions here."""

import time


class PreviewLimitedPreprocessor:
    """Old acquisition requests BGR every frame for HSV; YOLO needs only NV12.

    Keep all model inputs and coordinate mappings unchanged. Only sample the
    optional BGR preview. A failed preprocessing call must not consume its slot.
    """

    def __init__(self, prepare, web_fps, clock=time.monotonic):
        self.prepare = prepare
        self.web_fps = web_fps
        self.clock = clock
        self.last_preview = None

    def __call__(self, *args, **kwargs):
        now = self.clock()
        requested = kwargs.get("make_bgr", True)
        due = self.last_preview is None
        if self.last_preview is not None and self.web_fps > 0:
            due = now - self.last_preview >= 1.0 / self.web_fps
        if self.web_fps == 0:
            due = True
        make_preview = requested and self.web_fps >= 0 and due
        kwargs["make_bgr"] = make_preview
        result = self.prepare(*args, **kwargs)
        if make_preview:
            self.last_preview = now
        return result


def make_identity_resize_fast_path(original_resize, np):
    """Skip only exact-size, unrotated copies; other geometry stays unchanged."""
    def resize(y, uv, width, height, rotate_180=False):
        if (
            not rotate_180
            and width >= 2 and height >= 2
            and width % 2 == 0 and height % 2 == 0
            and y.shape == (height, width)
            and uv.shape == (height // 2, width // 2, 2)
        ):
            return np.ascontiguousarray(y), np.ascontiguousarray(uv)
        return original_resize(y, uv, width, height, rotate_180=rotate_180)
    return resize
