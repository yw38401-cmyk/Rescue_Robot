#!/usr/bin/env python3
"""Manually calibrate a vehicle-center corridor with two freely placed lines."""

import argparse
import json
import os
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


PAGE = r"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>小车中心范围标定</title><style>
html,body{margin:0;min-height:100%;background:#0e1014;color:#eee;font-family:sans-serif}
main{max-width:1350px;margin:auto;padding:10px;text-align:center}h1{font-size:24px;margin:6px}
#status{display:flex;gap:8px;justify-content:center;flex-wrap:wrap;margin:8px}.pill{background:#20242d;padding:7px 13px;border-radius:7px}
#help{background:#171a20;padding:9px;line-height:1.6;color:#d3dae6}.coords{font-family:monospace;color:#7ee7ff}
button{margin-left:8px;padding:6px 13px;border:0;border-radius:5px;cursor:pointer}
.video{position:relative;display:inline-block;max-width:100%;line-height:0;background:#000;margin-top:10px}
img{display:block;width:auto;max-width:100%;height:auto;max-height:calc(100vh - 210px)}
canvas{position:absolute;inset:0;width:100%;height:100%;touch-action:none;cursor:crosshair}
</style></head><body><main><h1>RDK X5 / 132GS 中心通行范围标定</h1>
<div id="status"><span class="pill" id="source">等待相机</span><span class="pill" id="fps">帧率 --</span><span class="pill" id="age">数据 --</span></div>
<div id="help">自由拖动四个圆点：<b style="color:#00e5ff">L1、L2</b> 确定左边界，<b style="color:#ff9f43">R1、R2</b> 确定右边界。两条线之间的绿色区域就是中心范围，松开鼠标自动保存。<br>
<span class="coords" id="coords">读取配置中……</span><button onclick="resetConfig()">恢复启动值</button></div>
<div class="video"><img id="video" src="/stream.mjpg"><canvas id="overlay"></canvas></div>
</main><script>
let cfg={left:[{x:.45,y:.12},{x:.32,y:.92}],right:[{x:.55,y:.12},{x:.48,y:.92}]};
let initialCfg=null,drag=null;const video=document.getElementById('video'),canvas=document.getElementById('overlay'),ctx=canvas.getContext('2d'),source=document.getElementById('source'),fps=document.getElementById('fps'),age=document.getElementById('age');
function clamp(v){return Math.max(0,Math.min(1,v));}
function resize(){const r=video.getBoundingClientRect();canvas.width=Math.max(1,Math.round(r.width));canvas.height=Math.max(1,Math.round(r.height));draw();}
function px(p){return{x:p.x*canvas.width,y:p.y*canvas.height};}
function drawLine(a,b,color){a=px(a);b=px(b);ctx.strokeStyle=color;ctx.lineWidth=4;ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.stroke();}
function drawPoint(p,label,color){p=px(p);ctx.fillStyle=color;ctx.beginPath();ctx.arc(p.x,p.y,13,0,Math.PI*2);ctx.fill();ctx.fillStyle='#071014';ctx.font='bold 12px sans-serif';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(label,p.x,p.y);}
function draw(){const w=canvas.width,h=canvas.height;if(!w||!h)return;ctx.clearRect(0,0,w,h);const l1=px(cfg.left[0]),l2=px(cfg.left[1]),r1=px(cfg.right[0]),r2=px(cfg.right[1]);
ctx.fillStyle='rgba(0,255,105,.16)';ctx.beginPath();ctx.moveTo(l1.x,l1.y);ctx.lineTo(l2.x,l2.y);ctx.lineTo(r2.x,r2.y);ctx.lineTo(r1.x,r1.y);ctx.closePath();ctx.fill();
drawLine(cfg.left[0],cfg.left[1],'#00e5ff');drawLine(cfg.right[0],cfg.right[1],'#ff9f43');
drawPoint(cfg.left[0],'L1','#00e5ff');drawPoint(cfg.left[1],'L2','#00e5ff');drawPoint(cfg.right[0],'R1','#ff9f43');drawPoint(cfg.right[1],'R2','#ff9f43');
document.getElementById('coords').textContent=`L1(${cfg.left[0].x.toFixed(4)},${cfg.left[0].y.toFixed(4)})  L2(${cfg.left[1].x.toFixed(4)},${cfg.left[1].y.toFixed(4)})  R1(${cfg.right[0].x.toFixed(4)},${cfg.right[0].y.toFixed(4)})  R2(${cfg.right[1].x.toFixed(4)},${cfg.right[1].y.toFixed(4)})`;}
function pointer(e){const r=canvas.getBoundingClientRect();return{x:clamp((e.clientX-r.left)/r.width),y:clamp((e.clientY-r.top)/r.height)};}
function nearest(p){let best=null,dist=1e9;for(const side of ['left','right'])for(let i=0;i<2;i++){const q=cfg[side][i],d=Math.hypot((p.x-q.x)*canvas.width,(p.y-q.y)*canvas.height);if(d<dist){dist=d;best={side,i};}}return dist<=45?best:null;}
canvas.addEventListener('pointerdown',e=>{const p=pointer(e);drag=nearest(p);if(!drag)return;canvas.setPointerCapture(e.pointerId);cfg[drag.side][drag.i]=p;draw();});
canvas.addEventListener('pointermove',e=>{if(!drag)return;cfg[drag.side][drag.i]=pointer(e);draw();});
async function finish(){if(!drag)return;drag=null;const r=await fetch('/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cfg)});if(!r.ok)alert(await r.text());}
canvas.addEventListener('pointerup',finish);canvas.addEventListener('pointercancel',finish);
async function load(){const r=await fetch('/config.json',{cache:'no-store'});cfg=await r.json();initialCfg=JSON.parse(JSON.stringify(cfg));resize();}
async function resetConfig(){cfg=JSON.parse(JSON.stringify(initialCfg));draw();await fetch('/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cfg)});}
async function refresh(){try{const r=await fetch('/state.json',{cache:'no-store'}),s=await r.json();source.textContent=`${s.topic} | ${s.eye} | ${s.width}×${s.height}`;fps.textContent=`RGB ${s.fps.toFixed(1)} FPS`;age.textContent=s.age<1?'数据正常':`延迟 ${s.age.toFixed(1)}s`;}catch(e){age.textContent='状态中断';}}
video.addEventListener('load',resize);window.addEventListener('resize',resize);load();setInterval(refresh,500);refresh();
</script></body></html>""".encode("utf-8")

DEFAULT_CONFIG={"left":[{"x":.45,"y":.12},{"x":.32,"y":.92}],"right":[{"x":.55,"y":.12},{"x":.48,"y":.92}]}

def validate(values):
    result={}
    for side in ("left","right"):
        points=values[side]
        if not isinstance(points,list) or len(points)!=2: raise ValueError(f"{side} must contain two points")
        result[side]=[]
        for point in points:
            x,y=float(point["x"]),float(point["y"])
            if not np.isfinite(x) or not np.isfinite(y) or not (0<=x<=1 and 0<=y<=1): raise ValueError("point coordinates must be in [0,1]")
            result[side].append({"x":x,"y":y})
    return result

class ConfigStore:
    def __init__(self,path):
        self.path=Path(path).expanduser().resolve();self.lock=threading.Lock();data=DEFAULT_CONFIG
        if self.path.exists(): data=json.loads(self.path.read_text(encoding="utf-8"))
        self.data=validate(data)
    def snapshot(self):
        with self.lock:return json.loads(json.dumps(self.data))
    def update(self,data):
        data=validate(data)
        with self.lock:
            self.data=data;self.path.parent.mkdir(parents=True,exist_ok=True);tmp=self.path.with_suffix(self.path.suffix+".tmp")
            tmp.write_text(json.dumps(data,indent=2,ensure_ascii=False)+"\n",encoding="utf-8");os.replace(tmp,self.path);return self.snapshot_unlocked()
    def snapshot_unlocked(self):return json.loads(json.dumps(self.data))

class Status:
    def __init__(self,topic,eye):self.lock=threading.Lock();self.data={"topic":topic,"eye":eye,"width":0,"height":0,"fps":0.,"last":0.}
    def update(self,w,h,fps):
        with self.lock:self.data.update(width=w,height=h,fps=fps,last=time.monotonic())
    def snapshot(self):
        with self.lock:r=dict(self.data)
        last=r.pop("last");r["age"]=time.monotonic()-last if last else 999.;return r

class CameraNode(Node):
    def __init__(self,args,frames,status):
        super().__init__("vehicle_center_range_web");self.args=args;self.frames=frames;self.status=status;self.last=0.;self.fps=0.
        self.create_subscription(Image,args.topic,self.on_image,qos_profile_sensor_data)
    def on_image(self,msg):
        now=time.monotonic()
        if self.args.max_fps>0 and now-self.last<1/self.args.max_fps:return
        dt=now-self.last if self.last else 0.;self.last=now
        image=CameraSubscriber.to_bgr(msg)
        if self.args.combined:
            half=image.shape[0]//2;image=image[:half] if self.args.eye=="left" else image[half:half*2]
        image=np.ascontiguousarray(cv2.rotate(image,cv2.ROTATE_180))
        if dt>0:self.fps=1/dt if not self.fps else self.fps*.9+(1/dt)*.1
        ok,jpg=cv2.imencode(".jpg",image,[cv2.IMWRITE_JPEG_QUALITY,self.args.quality])
        if ok:self.frames.update(jpg.tobytes());self.status.update(image.shape[1],image.shape[0],self.fps)

def handler(frames,configs,status):
    class H(BaseHTTPRequestHandler):
        def send(self,data,ctype="application/json; charset=utf-8",code=200):
            self.send_response(code);self.send_header("Content-Type",ctype);self.send_header("Content-Length",str(len(data)));self.send_header("Cache-Control","no-store");self.end_headers();self.wfile.write(data)
        def do_GET(self):
            if self.path in ("/","/index.html"):return self.send(PAGE,"text/html; charset=utf-8")
            if self.path=="/config.json":return self.send(json.dumps(configs.snapshot()).encode())
            if self.path=="/state.json":return self.send(json.dumps(status.snapshot()).encode())
            if self.path=="/stream.mjpg":
                self.send_response(200);self.send_header("Content-Type","multipart/x-mixed-replace; boundary=frame");self.end_headers();seq=-1
                try:
                    while True:
                        seq,jpg=frames.wait_next(seq)
                        if jpg:self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "+str(len(jpg)).encode()+b"\r\n\r\n"+jpg+b"\r\n")
                except (BrokenPipeError,ConnectionResetError):pass
                return
            self.send_error(404)
        def do_POST(self):
            if self.path!="/config":return self.send_error(404)
            try:
                data=json.loads(self.rfile.read(int(self.headers.get("Content-Length","0"))));self.send(json.dumps(configs.update(data)).encode())
            except Exception as exc:self.send(str(exc).encode(),"text/plain; charset=utf-8",HTTPStatus.BAD_REQUEST)
        def log_message(self,fmt,*args):print(f"[web] {self.address_string()} - {fmt%args}")
    return H

def main():
    p=argparse.ArgumentParser();p.add_argument("--topic",default="/image_combine_raw");p.add_argument("--eye",choices=("left","right"),default="left");p.add_argument("--combined",action=argparse.BooleanOptionalAction,default=True);p.add_argument("--config",default="vehicle_center_range_config.json");p.add_argument("--max-fps",type=float,default=15);p.add_argument("--quality",type=int,default=82);p.add_argument("--host",default="0.0.0.0");p.add_argument("--port",type=int,default=8087);args=p.parse_args()
    frames=FrameStore();configs=ConfigStore(args.config);status=Status(args.topic,args.eye);rclpy.init();node=CameraNode(args,frames,status);thread=threading.Thread(target=rclpy.spin,args=(node,),daemon=True);thread.start();server=ThreadingHTTPServer((args.host,args.port),handler(frames,configs,status))
    def stop(*_):threading.Thread(target=server.shutdown,daemon=True).start()
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop);print(f"Open http://<RDK-IP>:{args.port}");print(f"Configuration: {configs.path}")
    try:server.serve_forever()
    finally:
        server.server_close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        thread.join(timeout=2)
if __name__=="__main__":main()
