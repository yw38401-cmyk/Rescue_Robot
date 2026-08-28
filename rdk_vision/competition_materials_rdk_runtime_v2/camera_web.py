#!/usr/bin/env python3
"""Small ROS Image and MJPEG helpers shared by RDK camera applications."""

import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler

import cv2
import numpy as np


class FrameStore:
    """Thread-safe storage for the most recent JPEG frame."""

    def __init__(self):
        self.condition = threading.Condition()
        self.jpeg = None
        self.sequence = 0

    def update(self, jpeg):
        with self.condition:
            self.jpeg = jpeg
            self.sequence += 1
            self.condition.notify_all()

    def wait_next(self, previous, timeout=2.0):
        with self.condition:
            self.condition.wait_for(lambda: self.sequence != previous, timeout)
            return self.sequence, self.jpeg


class CameraSubscriber:
    """Conversion helpers for common ROS sensor_msgs/Image encodings."""

    @staticmethod
    def to_bgr(msg):
        encoding = msg.encoding.lower()
        raw = np.frombuffer(msg.data, dtype=np.uint8)

        if encoding in ("bgr8", "8uc3"):
            return raw.reshape(msg.height, msg.step)[:, : msg.width * 3].reshape(
                msg.height, msg.width, 3
            )
        if encoding == "rgb8":
            rgb = raw.reshape(msg.height, msg.step)[:, : msg.width * 3].reshape(
                msg.height, msg.width, 3
            )
            return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if encoding in ("mono8", "8uc1"):
            gray = raw.reshape(msg.height, msg.step)[:, : msg.width]
            return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if encoding in ("nv12", "nv21"):
            stride = msg.step or msg.width
            expected = stride * msg.height * 3 // 2
            if raw.size < expected:
                raise ValueError(
                    f"{encoding} buffer too small: {raw.size}, expected {expected}"
                )
            yuv = raw[:expected].reshape(msg.height * 3 // 2, stride)
            yuv = np.ascontiguousarray(yuv[:, : msg.width])
            conversion = (
                cv2.COLOR_YUV2BGR_NV12
                if encoding == "nv12"
                else cv2.COLOR_YUV2BGR_NV21
            )
            return cv2.cvtColor(yuv, conversion)
        if encoding in ("yuyv", "yuy2", "yuv422_yuy2"):
            yuv = raw.reshape(msg.height, msg.step)[:, : msg.width * 2].reshape(
                msg.height, msg.width, 2
            )
            return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_YUY2)
        raise ValueError(f"unsupported ROS image encoding: {msg.encoding!r}")


def make_handler(frames, page):
    """Build a request handler serving an HTML page and MJPEG stream."""

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(page)
                return
            if path == "/stream.mjpg":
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
                            + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                            + jpeg
                            + b"\r\n"
                        )
                except (BrokenPipeError, ConnectionResetError):
                    return
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def log_message(self, fmt, *args):
            print(f"[web] {self.address_string()} - {fmt % args}")

    return Handler
