#!/usr/bin/env python3
"""Publish a ROS 2 sensor_msgs/Image topic as an MJPEG web stream."""

import argparse
import signal
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


PAGE = """<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>RDK 132GS Camera</title>
  <style>
    html,body{margin:0;min-height:100%;background:#111;color:#eee;font-family:sans-serif}
    main{max-width:1100px;margin:auto;padding:20px;text-align:center}
    h1{font-size:22px;font-weight:500}.note{color:#aaa;margin-bottom:14px}
    img{display:block;width:auto;max-width:100%;max-height:calc(100vh - 125px);margin:auto;background:#000}
  </style>
</head>
<body><main>
  <h1>RDK 132GS MIPI 双目原始画面</h1>
  <div class="note">ROS 话题：/image_combine_raw</div>
  <img src="/stream.mjpg" alt="等待相机画面……">
</main></body></html>""".encode("utf-8")


class FrameStore:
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


class CameraSubscriber(Node):
    def __init__(self, topic, quality, frames):
        super().__init__('gs132_camera_web')
        self.quality = quality
        self.frames = frames
        self.last_error = ''
        self.create_subscription(
            Image, topic, self.on_image, qos_profile_sensor_data
        )
        self.get_logger().info(f'Waiting for images on {topic}')

    def on_image(self, msg):
        try:
            frame = self.to_bgr(msg)
            ok, encoded = cv2.imencode(
                '.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality]
            )
            if ok:
                self.frames.update(encoded.tobytes())
        except Exception as exc:
            message = f'{type(exc).__name__}: {exc}'
            if message != self.last_error:
                self.get_logger().error(message)
                self.last_error = message

    @staticmethod
    def to_bgr(msg):
        enc = msg.encoding.lower()
        raw = np.frombuffer(msg.data, dtype=np.uint8)

        if enc in ('bgr8', '8uc3'):
            return raw.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(
                msg.height, msg.width, 3
            )
        if enc == 'rgb8':
            rgb = raw.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(
                msg.height, msg.width, 3
            )
            return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if enc in ('mono8', '8uc1'):
            gray = raw.reshape(msg.height, msg.step)[:, :msg.width]
            return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if enc in ('nv12', 'nv21'):
            # Some ROS camera drivers report logical image height while data also
            # contains the half-height UV plane. Use the byte count as authority.
            stride = msg.step or msg.width
            expected = stride * msg.height * 3 // 2
            if raw.size < expected:
                raise ValueError(
                    f'{enc} buffer too small: {raw.size}, expected {expected}'
                )
            yuv = raw[:expected].reshape(msg.height * 3 // 2, stride)
            yuv = yuv[:, :msg.width]
            code = cv2.COLOR_YUV2BGR_NV12 if enc == 'nv12' else cv2.COLOR_YUV2BGR_NV21
            return cv2.cvtColor(yuv, code)
        if enc in ('yuyv', 'yuy2', 'yuv422_yuy2'):
            yuv = raw.reshape(msg.height, msg.step)[:, :msg.width * 2].reshape(
                msg.height, msg.width, 2
            )
            return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_YUY2)

        raise ValueError(
            f'unsupported encoding {msg.encoding!r}; '
            'supported: bgr8, rgb8, mono8, nv12, nv21, yuyv'
        )


def make_handler(frames, page=PAGE):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(page)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(page)
                return
            if self.path == '/stream.mjpg':
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
                self.end_headers()
                sequence = -1
                try:
                    while True:
                        sequence, jpeg = frames.wait_next(sequence)
                        if jpeg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n')
                        self.wfile.write(f'Content-Length: {len(jpeg)}\r\n\r\n'.encode())
                        self.wfile.write(jpeg)
                        self.wfile.write(b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            self.send_error(HTTPStatus.NOT_FOUND)

        def log_message(self, fmt, *args):
            print(f'[web] {self.address_string()} - {fmt % args}')

    return Handler


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/image_combine_raw')
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--quality', type=int, default=85, choices=range(1, 101))
    return parser.parse_args()


def main():
    args = parse_args()
    frames = FrameStore()
    rclpy.init()
    node = CameraSubscriber(args.topic, args.quality, frames)
    executor_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    executor_thread.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(frames))

    def stop(_signum=None, _frame=None):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f'Open http://<RDK-IP>:{args.port} in a browser')
    try:
        server.serve_forever()
    finally:
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        executor_thread.join(timeout=2)


if __name__ == '__main__':
    main()
