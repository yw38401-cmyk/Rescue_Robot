#!/usr/bin/env python3
"""Calibrate a four-point capture trapezoid on the single-left capture view."""

import argparse
import json
import signal
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from camera_web import CameraSubscriber, FrameStore
from capture_range_config import (
    COORDINATE_SPACE,
    POINT_ORDER,
    SCHEMA_VERSION,
    default_capture_config,
    load_capture_config,
    save_capture_config,
)


PAGE = r"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>套取范围四点标定</title><style>
html,body{margin:0;min-height:100%;background:#0e1014;color:#eee;font-family:sans-serif}
main{max-width:1350px;margin:auto;padding:10px;text-align:center}h1{font-size:24px;margin:6px}
#status,#buttons{display:flex;gap:8px;justify-content:center;flex-wrap:wrap;margin:8px}.pill{background:#20242d;padding:7px 13px;border-radius:7px}
#help{background:#171a20;padding:9px;line-height:1.6;color:#d3dae6}.coords{font-family:monospace;color:#7ee7ff;overflow-wrap:anywhere}
button{padding:7px 13px;border:0;border-radius:5px;cursor:pointer}.primary{background:#087db8;color:#fff;font-weight:bold}.warn{background:#665000;color:#fff}
.video{position:relative;display:inline-block;max-width:100%;line-height:0;background:#000;margin-top:10px}
img{display:block;width:auto;max-width:100%;height:auto;max-height:calc(100vh - 260px)}
canvas{position:absolute;inset:0;width:100%;height:100%;touch-action:none;cursor:crosshair}
</style></head><body><main><h1>RDK X5 / 132GS 套取范围四点标定</h1>
<div id="status"><span class="pill" id="source">等待相机</span><span class="pill" id="fps">帧率 --</span><span class="pill" id="saveState">尚未保存</span></div>
<div id="help"><b>绿色区域和两侧彩线</b>是已经保存的车辆中心范围；<b style="color:#00e5ff">青色梯形</b>是套取范围，两者允许重合。<br>
<span id="guide">点击“开始标定”，依次点击：左上 → 右上 → 右下 → 左下。第4点完成后自动保存。</span><br>
<span class="coords" id="coords">读取配置中……</span></div>
<div id="buttons"><button class="primary" onclick="startCalibration()">开始标定</button><button class="warn" onclick="undoPoint()">撤销上一点</button><button onclick="cancelCalibration()">取消</button><button onclick="restoreSaved()">恢复已保存值</button></div>
<div class="video"><img id="video" src="/stream.mjpg"><canvas id="overlay"></canvas></div>
</main><script>
const order=['top_left','top_right','bottom_right','bottom_left'];
const labels=['左上 TL','右上 TR','右下 BR','左下 BL'];
let center=null,saved=null,draft=[],calibrating=false,saving=false;
const video=document.getElementById('video'),canvas=document.getElementById('overlay'),ctx=canvas.getContext('2d');
function clamp(v){return Math.max(0,Math.min(1,v));}
function resize(){const r=video.getBoundingClientRect();canvas.width=Math.max(1,Math.round(r.width));canvas.height=Math.max(1,Math.round(r.height));draw();}
function pixel(p){return{x:p.x*canvas.width,y:p.y*canvas.height};}
function path(points,color,width=3,fill=null,dash=[]){if(!points||!points.length)return;ctx.beginPath();const first=pixel(points[0]);ctx.moveTo(first.x,first.y);for(let i=1;i<points.length;i++){const p=pixel(points[i]);ctx.lineTo(p.x,p.y);}ctx.closePath();if(fill){ctx.fillStyle=fill;ctx.fill();}ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);}
function line(a,b,color,width=3,dash=[]){const p=pixel(a),q=pixel(b);ctx.beginPath();ctx.moveTo(p.x,p.y);ctx.lineTo(q.x,q.y);ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);}
function handle(point,label,color){const p=pixel(point);ctx.beginPath();ctx.arc(p.x,p.y,11,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();ctx.fillStyle='#001014';ctx.font='bold 10px sans-serif';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(label,p.x,p.y);}
function drawCenter(){if(!center)return;const polygon=[center.left[0],center.left[1],center.right[1],center.right[0]];path(polygon,'rgba(0,0,0,0)',0,'rgba(0,255,105,.14)');line(center.left[0],center.left[1],'#00ff70',3);line(center.right[0],center.right[1],'#ff9f43',3);const top={x:(center.left[0].x+center.right[0].x)/2,y:(center.left[0].y+center.right[0].y)/2};const bottom={x:(center.left[1].x+center.right[1].x)/2,y:(center.left[1].y+center.right[1].y)/2};line(top,bottom,'#ffe600',2,[9,6]);}
function visiblePoints(){return draft.length?draft:(saved?saved.points:[]);}
function draw(){ctx.clearRect(0,0,canvas.width,canvas.height);drawCenter();const points=visiblePoints();if(points.length){path(points,draft.length===4?'#ffe600':'#00e5ff',4,'rgba(0,229,255,.12)',draft.length<4?[8,5]:[]);points.forEach((p,i)=>handle(p,order[i]?.replace('top_','T').replace('bottom_','B').replace('left','L').replace('right','R')||String(i+1),draft.length?'#ffe600':'#fff'));}updateText();}
function updateText(){const guide=document.getElementById('guide');guide.textContent=calibrating?(draft.length<4?`请点击第 ${draft.length+1} 点：${labels[draft.length]}`:'正在保存……'):'点击“开始标定”，依次点击：左上 → 右上 → 右下 → 左下。第4点完成后自动保存。';const points=visiblePoints();document.getElementById('coords').textContent=points.length?points.map((p,i)=>`${order[i]}=(${p.x.toFixed(5)},${p.y.toFixed(5)})`).join('  '):'尚无套取范围参数';}
function pointer(e){const r=canvas.getBoundingClientRect();return{x:clamp((e.clientX-r.left)/r.width),y:clamp((e.clientY-r.top)/r.height)};}
function startCalibration(){draft=[];calibrating=true;draw();}
function undoPoint(){if(calibrating&&draft.length){draft.pop();draw();}}
function cancelCalibration(){draft=[];calibrating=false;draw();}
function restoreSaved(){draft=[];calibrating=false;draw();}
canvas.addEventListener('pointerdown',async e=>{if(!calibrating||saving)return;e.preventDefault();draft.push(pointer(e));draw();if(draft.length===4)await saveDraft();});
async function saveDraft(){saving=true;const response=await fetch('/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({points:draft})});if(!response.ok){alert(await response.text());draft=[];saving=false;draw();return;}saved=await response.json();draft=[];calibrating=false;saving=false;document.getElementById('saveState').textContent='参数已保存';draw();}
async function load(){const [centerResponse,captureResponse]=await Promise.all([fetch('/center-config.json',{cache:'no-store'}),fetch('/config.json',{cache:'no-store'})]);if(!centerResponse.ok)throw new Error(await centerResponse.text());center=await centerResponse.json();if(!captureResponse.ok)throw new Error(await captureResponse.text());saved=await captureResponse.json();resize();}
async function refresh(){try{const response=await fetch('/state.json',{cache:'no-store'}),state=await response.json();document.getElementById('source').textContent=`${state.topic} | ${state.width}×${state.height}`;document.getElementById('fps').textContent=`RGB ${state.fps.toFixed(1)} FPS`;document.getElementById('saveState').textContent=state.calibrated?'参数已保存':'等待正式标定';}catch(e){document.getElementById('saveState').textContent='状态连接中断';}}
video.addEventListener('load',resize);window.addEventListener('resize',resize);load().catch(e=>document.getElementById('coords').textContent=`配置读取失败：${e}`);setInterval(refresh,500);refresh();
</script></body></html>""".encode("utf-8")


def validate_center_config(values):
    result = {}
    for side in ("left", "right"):
        points = values.get(side)
        if not isinstance(points, list) or len(points) != 2:
            raise ValueError(f"center {side} must contain exactly two points")
        result[side] = []
        for point in points:
            x = float(point["x"])
            y = float(point["y"])
            if not np.isfinite(x) or not np.isfinite(y):
                raise ValueError("center-line coordinate must be finite")
            if not 0.0 <= x <= 1.0 or not 0.0 <= y <= 1.0:
                raise ValueError("center-line coordinate must be within [0, 1]")
            result[side].append({"x": x, "y": y})
    return result


class CalibrationStore:
    def __init__(self, center_path, capture_path):
        self.lock = threading.Lock()
        self.center_path = Path(center_path).expanduser().resolve()
        self.center = validate_center_config(
            json.loads(self.center_path.read_text(encoding="utf-8"))
        )
        self.capture_path, capture = load_capture_config(
            capture_path, allow_missing=True
        )
        self.capture = capture if capture is not None else default_capture_config()

    def center_snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.center))

    def capture_snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.capture))

    def save_points(self, points, width, height):
        values = {
            "schema_version": SCHEMA_VERSION,
            "coordinate_space": COORDINATE_SPACE,
            "calibrated": True,
            "frame_width": int(width),
            "frame_height": int(height),
            "point_order": list(POINT_ORDER),
            "points": points,
        }
        saved = save_capture_config(self.capture_path, values)
        with self.lock:
            self.capture = saved
            return self.capture_snapshot_unlocked()

    def capture_snapshot_unlocked(self):
        return json.loads(json.dumps(self.capture))


class CameraStatus:
    def __init__(self, topic):
        self.lock = threading.Lock()
        self.data = {"topic": topic, "width": 0, "height": 0,
                     "fps": 0.0, "last": 0.0}

    def update(self, width, height, fps):
        with self.lock:
            self.data.update(width=width, height=height, fps=fps,
                             last=time.monotonic())

    def snapshot(self, calibrated):
        with self.lock:
            result = dict(self.data)
        last = result.pop("last")
        result["age"] = time.monotonic() - last if last else 999.0
        result["calibrated"] = bool(calibrated)
        return result


class CameraNode(Node):
    def __init__(self, args, frames, status):
        super().__init__("vehicle_capture_range_web")
        self.args = args
        self.frames = frames
        self.status = status
        self.last_frame_time = 0.0
        self.smoothed_fps = 0.0
        self.create_subscription(
            Image, args.topic, self.on_image, qos_profile_sensor_data
        )

    def on_image(self, message):
        now = time.monotonic()
        if (self.args.max_fps > 0.0 and self.last_frame_time and
                now - self.last_frame_time < 1.0 / self.args.max_fps):
            return
        elapsed = now - self.last_frame_time if self.last_frame_time else 0.0
        self.last_frame_time = now
        frame = CameraSubscriber.to_bgr(message)
        if self.args.combined:
            half = frame.shape[0] // 2
            frame = frame[:half] if self.args.eye == "left" else frame[half:half * 2]
        if self.args.rotate_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        if self.args.processing_width > 0 and frame.shape[1] != self.args.processing_width:
            processing_height = int(round(
                frame.shape[0] * self.args.processing_width / float(frame.shape[1])
            ))
            processing_height = max(2, processing_height & ~1)
            frame = cv2.resize(
                frame,
                (self.args.processing_width, processing_height),
                interpolation=cv2.INTER_AREA,
            )
        if elapsed > 0.0:
            fps = 1.0 / elapsed
            self.smoothed_fps = fps if not self.smoothed_fps else (
                self.smoothed_fps * 0.9 + fps * 0.1
            )
        encoded, jpeg = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.args.quality]
        )
        if encoded:
            self.frames.update(jpeg.tobytes())
            self.status.update(frame.shape[1], frame.shape[0], self.smoothed_fps)


def make_handler(frames, status, store):
    class Handler(BaseHTTPRequestHandler):
        def send_bytes(self, payload, content_type, status_code=HTTPStatus.OK):
            self.send_response(status_code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(payload)

        def send_json(self, values, status_code=HTTPStatus.OK):
            self.send_bytes(
                json.dumps(values, ensure_ascii=False).encode("utf-8"),
                "application/json; charset=utf-8", status_code,
            )

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                return self.send_bytes(PAGE, "text/html; charset=utf-8")
            if self.path == "/center-config.json":
                return self.send_json(store.center_snapshot())
            if self.path == "/config.json":
                return self.send_json(store.capture_snapshot())
            if self.path == "/state.json":
                capture = store.capture_snapshot()
                return self.send_json(status.snapshot(capture["calibrated"]))
            if self.path == "/stream.mjpg":
                self.send_response(HTTPStatus.OK)
                self.send_header(
                    "Content-Type", "multipart/x-mixed-replace; boundary=frame"
                )
                self.end_headers()
                sequence = -1
                try:
                    while True:
                        sequence, jpeg = frames.wait_next(sequence)
                        if jpeg:
                            self.wfile.write(
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpeg)).encode("ascii")
                                + b"\r\n\r\n" + jpeg + b"\r\n"
                            )
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            if self.path != "/config":
                return self.send_error(HTTPStatus.NOT_FOUND)
            try:
                length = int(self.headers.get("Content-Length", "0"))
                values = json.loads(self.rfile.read(length))
                camera = status.snapshot(False)
                if camera["width"] < 1 or camera["height"] < 1:
                    raise ValueError("camera frame is not ready")
                saved = store.save_points(
                    values.get("points"), camera["width"], camera["height"]
                )
                self.send_json(saved)
            except Exception as error:
                self.send_bytes(
                    str(error).encode("utf-8"), "text/plain; charset=utf-8",
                    HTTPStatus.BAD_REQUEST,
                )

        def log_message(self, message, *args):
            print(f"[capture-calibration] {self.address_string()} - {message % args}")

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/image_raw")
    parser.add_argument("--eye", choices=("left", "right"), default="left")
    parser.add_argument(
        "--combined", action=argparse.BooleanOptionalAction, default=False
    )
    parser.add_argument(
        "--rotate-180", action=argparse.BooleanOptionalAction, default=False
    )
    parser.add_argument("--processing-width", type=int, default=640)
    parser.add_argument("--center-config", default="vehicle_center_search_config.json")
    parser.add_argument("--capture-config", default="vehicle_capture_range_config.json")
    parser.add_argument("--max-fps", type=float, default=15.0)
    parser.add_argument("--quality", type=int, default=82, choices=range(1, 101))
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8089)
    args = parser.parse_args()
    if args.processing_width < 2:
        raise ValueError("--processing-width must be at least 2")

    frames = FrameStore()
    status = CameraStatus(args.topic)
    store = CalibrationStore(args.center_config, args.capture_config)
    rclpy.init()
    node = CameraNode(args, frames, status)
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    server = ThreadingHTTPServer(
        (args.host, args.port), make_handler(frames, status, store)
    )

    def stop(*_args):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f"Open http://<RDK-IP>:{args.port}")
    print(f"Center config: {store.center_path}")
    print(f"Capture config: {store.capture_path}")
    try:
        server.serve_forever()
    finally:
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
