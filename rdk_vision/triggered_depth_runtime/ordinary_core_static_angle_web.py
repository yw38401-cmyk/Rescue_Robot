#!/usr/bin/env python3
"""Static nearest-material angle viewer built on the alignment pipeline."""

import sys

import ordinary_core_nearest_align_web as base


ANGLE_PAGE = """<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>静止物块角度测量</title>
  <style>
    html,body{margin:0;min-height:100%;background:#111;color:#eee;font-family:sans-serif}
    main{width:min(98vw,1700px);margin:auto;padding:10px;text-align:center}
    h1{font-size:24px;margin:8px}.status{font-size:32px;font-weight:700;padding:12px;border-radius:8px;background:#292929}
    .left{background:#745900}.right{background:#745900}.aligned{background:#087a36}
    .grid{display:grid;grid-template-columns:repeat(4,minmax(150px,1fr));gap:8px;margin:10px 0}
    .card{background:#1d222b;border-radius:8px;padding:10px}.value{font-size:28px;font-weight:700}.label{color:#aaa;margin-top:4px}
    img{display:block;width:100%;height:auto;background:#000}.note{color:#aaa;margin:8px}
    @media(max-width:800px){.grid{grid-template-columns:repeat(2,1fr)}.status{font-size:22px}}
  </style>
</head>
<body><main>
  <h1>RDK X5 · GS130W · 静止物块角度测量</h1>
  <div id="status" class="status">等待最近物块和有效深度</div>
  <div class="grid">
    <div class="card"><div id="angle" class="value">--°</div><div class="label">相对车身中轴角度（左负右正）</div></div>
    <div class="card"><div id="range" class="value">-- m</div><div class="label">相机直线距离</div></div>
    <div class="card"><div id="lateral" class="value">-- cm</div><div class="label">估算横向偏移（左负右正）</div></div>
    <div class="card"><div id="coverage" class="value">--%</div><div class="label">检测框位于对准区域内的比例</div></div>
  </div>
  <div id="performance" class="note">推理帧率 -- FPS，处理耗时 -- ms</div>
  <img src="/stream.mjpg" alt="等待相机画面……">
  <div class="note">角度零点来自 vehicle_center_range_config.json；结果使用最近5帧中值，仅用于静止标定测试。</div>
  <script>
  function numberOrNull(value){return Number.isFinite(Number(value))?Number(value):null}
  async function refresh(){try{
    const a=await fetch('/alignment.json',{cache:'no-store'}).then(r=>r.json());
    const angle=numberOrNull(a.angle_deg), range=numberOrNull(a.range);
    const lateral=numberOrNull(a.lateral_m), coverage=numberOrNull(a.box_inside_ratio);
    const s=document.getElementById('status');s.className='status '+(a.state||'');s.textContent=a.message||'等待最近物块和有效深度';
    document.getElementById('angle').textContent=angle===null?'--°':`${angle>=0?'+':''}${angle.toFixed(2)}°`;
    document.getElementById('range').textContent=range===null?'-- m':`${range.toFixed(3)} m`;
    document.getElementById('lateral').textContent=lateral===null?'-- cm':`${lateral>=0?'+':''}${(lateral*100).toFixed(1)} cm`;
    document.getElementById('coverage').textContent=coverage===null?'--%':`${(coverage*100).toFixed(1)}%`;
    document.getElementById('performance').textContent=`推理帧率 ${(a.fps||0).toFixed(1)} FPS，处理耗时 ${(a.processing_ms||0).toFixed(1)} ms`;
  }catch(e){}}
  setInterval(refresh,200);refresh();
  </script>
</main></body></html>""".encode("utf-8")


def main():
    if not any(arg == "--port" or arg.startswith("--port=") for arg in sys.argv):
        sys.argv.extend(["--port", "8088"])
    base.PAGE = ANGLE_PAGE
    base.main()


if __name__ == "__main__":
    main()
