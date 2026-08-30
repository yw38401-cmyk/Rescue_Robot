"""Fast NV12 preprocessing used by the high-frame-rate SEARCH phase."""

import cv2
import numpy as np


def _even(value):
    return max(2, int(value) & ~1)


def split_nv12(data, width, height, step):
    """Return cropped Y and interleaved UV planes without RGB conversion."""
    width = int(width)
    height = int(height)
    step = int(step) if step else width
    if width % 2 or height % 2 or step < width:
        raise ValueError(
            f"invalid NV12 geometry: width={width}, height={height}, step={step}"
        )
    raw = np.frombuffer(data, dtype=np.uint8)
    required = step * height * 3 // 2
    if raw.size < required:
        raise ValueError(f"short NV12 frame: got {raw.size}, need {required}")
    rows = raw[:required].reshape(height * 3 // 2, step)
    y = rows[:height, :width]
    uv = rows[height:, :width].reshape(height // 2, width // 2, 2)
    return y, uv


def select_vertical_eye(y, uv, eye):
    """Select one eye from a vertically combined dual-camera NV12 frame."""
    if eye is None:
        return y, uv
    if eye not in ("left", "right"):
        raise ValueError(f"combined NV12 requires left or right eye, got {eye}")
    combined_height = y.shape[0]
    if combined_height % 4:
        raise ValueError(
            f"combined NV12 height must be divisible by 4, got {combined_height}"
        )
    eye_height = combined_height // 2
    if eye == "left":
        return y[:eye_height], uv[: eye_height // 2]
    return y[eye_height:], uv[eye_height // 2 :]


def resize_nv12(y, uv, width, height, rotate_180=False):
    """Rotate and resize NV12 in Y/UV space, avoiding a full-size BGR frame."""
    width = _even(width)
    height = _even(height)
    if rotate_180:
        y = y[::-1, ::-1]
        # Reverse UV sample positions but preserve the U,V byte order.
        uv = uv[::-1, ::-1, :]
    resized_y = cv2.resize(y, (width, height), interpolation=cv2.INTER_AREA)
    resized_uv = cv2.resize(
        uv,
        (width // 2, height // 2),
        interpolation=cv2.INTER_AREA,
    )
    return np.ascontiguousarray(resized_y), np.ascontiguousarray(resized_uv)


def pack_nv12(y, uv):
    height, width = y.shape
    if uv.shape != (height // 2, width // 2, 2):
        raise ValueError(f"Y/UV shape mismatch: {y.shape}, {uv.shape}")
    return np.concatenate((y.reshape(-1), uv.reshape(-1)))


def nv12_to_bgr(y, uv):
    height, width = y.shape
    packed = pack_nv12(y, uv).reshape(height * 3 // 2, width)
    return cv2.cvtColor(packed, cv2.COLOR_YUV2BGR_NV12)


def letterbox_nv12(y, uv, target_height, target_width, y_fill=114):
    """YOLOv5 letterbox directly in NV12 and return mapping parameters."""
    source_height, source_width = y.shape
    target_height = _even(target_height)
    target_width = _even(target_width)
    ratio = min(
        target_width / float(source_width),
        target_height / float(source_height),
    )
    resized_width = min(target_width, _even(round(source_width * ratio)))
    resized_height = min(target_height, _even(round(source_height * ratio)))
    resized_y, resized_uv = resize_nv12(
        y, uv, resized_width, resized_height, rotate_180=False
    )

    # Chroma samples cover 2x2 luma pixels, so all offsets remain even.
    left = ((target_width - resized_width) // 2) & ~1
    top = ((target_height - resized_height) // 2) & ~1
    canvas_y = np.full((target_height, target_width), y_fill, dtype=np.uint8)
    canvas_uv = np.full(
        (target_height // 2, target_width // 2, 2), 128, dtype=np.uint8
    )
    canvas_y[top : top + resized_height, left : left + resized_width] = resized_y
    canvas_uv[
        top // 2 : (top + resized_height) // 2,
        left // 2 : (left + resized_width) // 2,
    ] = resized_uv
    actual_ratio = resized_width / float(source_width)
    return pack_nv12(canvas_y, canvas_uv), actual_ratio, (left, top)


def prepare_search_frame(
    data,
    source_width,
    source_height,
    source_step,
    processing_width,
    model_height,
    model_width,
    rotate_180,
    make_bgr=True,
    combined_eye=None,
    make_model_input=True,
):
    """Build the small display frame and BPU input from one raw NV12 frame."""
    y, uv = split_nv12(data, source_width, source_height, source_step)
    y, uv = select_vertical_eye(y, uv, combined_eye)
    source_height = y.shape[0]
    processing_width = _even(processing_width or source_width)
    processing_height = _even(
        round(source_height * processing_width / float(source_width))
    )
    y, uv = resize_nv12(
        y, uv, processing_width, processing_height, rotate_180=rotate_180
    )
    if make_model_input:
        model_input, ratio, padding = letterbox_nv12(
            y, uv, model_height, model_width
        )
        model_input = np.ascontiguousarray(model_input)
    else:
        # During a short depth burst the SEARCH BPU is paused, but this small
        # BGR preview is still generated so the browser connection stays live.
        model_input = None
        ratio = 1.0
        padding = (0, 0)
    # RGB conversion is sampled only when the low-rate web preview needs it.
    frame = nv12_to_bgr(y, uv) if make_bgr else None
    return (
        frame,
        model_input,
        ratio,
        padding,
        (processing_height, processing_width),
    )
