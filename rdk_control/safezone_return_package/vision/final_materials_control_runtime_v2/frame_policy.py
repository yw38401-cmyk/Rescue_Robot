"""Reject old frames across GS130W single/dual camera restarts."""

import math


def frame_is_fresh(message, epoch, now, combined=False, last_stamp=0.0):
    stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    if not all(math.isfinite(value) for value in (stamp, epoch, now)):
        return False
    if stamp <= epoch or stamp <= last_stamp or not 0 <= now - stamp <= 0.5:
        return False
    width, height = int(message.width), int(message.height)
    if combined:
        if height % 2:
            return False
        height //= 2
    # 270-degree rotation may be reflected in message geometry by the driver.
    # Neither case accepts a single-eye image as a combined stereo image.
    if (width, height) not in ((1280, 1088), (1088, 1280)):
        return False
    full_height = int(message.height)
    step = int(message.step) or width
    return (
        message.encoding.lower() == "nv12"
        and step >= width
        and len(message.data) >= step * full_height * 3 // 2
    )


def paused_observation(observation):
    """Do not turn a camera-switch heartbeat into a fresh target observation."""
    result = dict(observation)
    result.update(state="camera_switch", display_state="search", aligned=False,
                  inference_paused=True, fps=0.0,
                  message="相机切换/测深中，等待新的左目画面；车辆须保持停车")
    return result
