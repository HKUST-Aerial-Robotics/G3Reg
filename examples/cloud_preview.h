#pragma once

#include "cloud/point_cloud.h"
#include <algorithm>
#include <fstream>
#include <iomanip>

namespace g3reg::demo {
    // Self-contained preview for the two demo point clouds. The PCDs hold all points.
    template<class Point>
    bool writePreview(const std::string &filename, const cloud::PointCloud<Point> &first,
                      const cloud::PointCloud<Point> &second, const char *first_label, const char *second_label) {
        std::ofstream html(filename);
        if (!html) return false;
        html << R"(<!doctype html>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>G3Reg point cloud preview</title>
<style>
body{margin:0;background:#111821;color:#e9eff8;font:14px system-ui,sans-serif}
header{padding:12px;display:flex;gap:20px;align-items:center;flex-wrap:wrap}
canvas{display:block;width:100%;height:calc(100vh - 70px);touch-action:none;cursor:grab}
</style>
<header><label><input id="first" type="checkbox" checked>)" << first_label
             << R"(</label><label><input id="second" type="checkbox" checked>)" << second_label
             << R"(</label><span>Drag to rotate · Scroll to zoom · Double click to reset</span></header>
<canvas id="cloud" aria-label="Point cloud preview"></canvas>
<script>
const groups = [)" << std::setprecision(7);
        auto points = [&](const auto &cloud, int default_color) {
            html << "new Float32Array([";
            const auto step = std::max<std::size_t>(1, (cloud.size() + 39999) / 40000);
            for (std::size_t i = 0; i < cloud.size(); i += step) {
                const auto &p = cloud[i];
                if (!p.getVector3fMap().allFinite()) continue;
                int color = default_color;
                if constexpr (std::is_same_v<Point, g3reg::cloud::PointXYZRGB>)
                    color = (int(p.r) << 16) | (int(p.g) << 8) | int(p.b);
                html << p.x << ',' << p.y << ',' << p.z << ',' << color << ',';
            }
            html << "])";
        };
        points(first, 0xffb400);
        html << ',';
        points(second, 0x00a6ed);
        html << R"(];
const canvas = document.querySelector('canvas'), ctx = canvas.getContext('2d');
const toggles = ['first','second'].map(id => document.getElementById(id));
let low = [Infinity,Infinity,Infinity], high = low.map(x => -x);
for (const a of groups) for (let i=0;i<a.length;i+=4) for (let k=0;k<3;k++) {
  low[k]=Math.min(low[k],a[i+k]); high[k]=Math.max(high[k],a[i+k]);
}
const center = low.map((x,k) => (x+high[k])/2);
const span = Math.max(1,...high.map((x,k) => x-low[k]));
let yaw=0.25,pitch=0.75,zoom=1,dragging=false;
function draw() {
  const w=canvas.clientWidth,h=canvas.clientHeight,d=devicePixelRatio||1;
  canvas.width=w*d; canvas.height=h*d; ctx.scale(d,d);
  const s=Math.min(w,h)*0.9*zoom/span;
  const ca=Math.cos(yaw),sa=Math.sin(yaw),cb=Math.cos(pitch),sb=Math.sin(pitch);
  const palette=new Map();
  for (let j=0;j<groups.length;j++) if (toggles[j].checked) {
    const a=groups[j];
    for (let i=0;i<a.length;i+=4) {
      const x=a[i]-center[0],y=a[i+1]-center[1],z=a[i+2]-center[2];
      const color=a[i+3];
      if (!palette.has(color)) palette.set(color,'#'+color.toString(16).padStart(6,'0'));
      ctx.fillStyle=palette.get(color);
      ctx.fillRect(w/2+s*(ca*x-sa*y),h/2+s*(cb*(sa*x+ca*y)-sb*z),1.6,1.6);
    }
  }
}
canvas.onpointerdown=e=>{dragging=true;canvas.setPointerCapture(e.pointerId);};
canvas.onpointerup=canvas.onpointercancel=()=>{dragging=false;};
canvas.onpointermove=e=>{if(dragging){yaw+=e.movementX*0.008;pitch+=e.movementY*0.008;draw();}};
canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(0.2,Math.min(20,zoom*Math.exp(-e.deltaY*0.001)));draw();},{passive:false});
canvas.ondblclick=()=>{yaw=0.25;pitch=0.75;zoom=1;draw();};
toggles.forEach(input=>input.onchange=draw); window.onresize=draw; draw();
</script>
)";
        html.flush();
        return static_cast<bool>(html);
    }
}
