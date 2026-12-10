"""12/3 などの保存済みの記録から、検知 → 接近 → 横付けの画面(viz_render)を動画にする。機体は不要。2026-12-08

  python3 -s viz_replay.py --frames frames_1203_084658.jsonl --trace trace_1203_0846.csv \
      --side-trace side_trace_1203_0846.csv --out out.mp4

カメラ画像と点群の記録は約1秒ごと(検出結果・速度指令は 0.05〜0.1秒ごと)なので、画像と点群は1秒おきに切り替わる。
"""
import argparse
import bisect
import csv
import glob
import json
import math
import os
import subprocess
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from panel_detection_ros.panel_core import fit_floor
from panel_detection_ros.viz_render import H, W, render

ap = argparse.ArgumentParser()
ap.add_argument('--data', default=os.path.expanduser('~/panel_detect/data/go2_live_run'))
ap.add_argument('--logs', default=os.path.expanduser('~/panel_detect/logs'))
ap.add_argument('--frames', required=True)
ap.add_argument('--trace', required=True)
ap.add_argument('--side-trace', default='')
ap.add_argument('--standoff', type=float, default=1.20)
ap.add_argument('--out', required=True)
ap.add_argument('--fps', type=int, default=10)
ap.add_argument('--plan', default='')
a = ap.parse_args()

frames = [json.loads(l) for l in open(os.path.join(a.data, a.frames))]
ft = [f['t'] for f in frames]
tr = list(csv.DictReader(open(os.path.join(a.logs, a.trace))))
tt = [float(r['t']) for r in tr]
sd = list(csv.DictReader(open(os.path.join(a.logs, a.side_trace)))) if a.side_trace else []
stt = [float(r['t']) for r in sd]
t0, t1 = tt[0] - 2.0, (stt[-1] if sd else tt[-1]) + 3.0

def stamped(pat):
    fs = [(os.path.getmtime(f), f) for f in glob.glob(os.path.join(a.data, pat))]
    fs = sorted(x for x in fs if t0 - 3 <= x[0] <= t1 + 1)
    return [x[0] for x in fs], [x[1] for x in fs]

day = time.strftime('%m%d', time.localtime(t0))
it, ifs = stamped(f'go2live{day}*.jpg')
ct, cfs = stamped(f'cloud{day}*.npy')
print(f'{t1 - t0:.1f}s  画像{len(ifs)} 点群{len(cfs)} 検出{len(frames)} 接近{len(tr)} 横付け{len(sd)}')

def last(ts, t):
    i = bisect.bisect_right(ts, t) - 1
    return i if i >= 0 else None

def to_body(p, pose):
    x, y, yaw = pose
    dx, dy = p[0] - x, p[1] - y
    return (dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw))

def to_odom(q, pose):
    x, y, yaw = pose
    return (x + q[0] * math.cos(yaw) - q[1] * math.sin(yaw), y + q[0] * math.sin(yaw) + q[1] * math.cos(yaw))

pose_of = lambda r: (float(r['x']), float(r['y']), math.radians(float(r['yaw_deg'])))
side_plate = side_goal = None
if sd:
    i = last(ft, stt[0])
    pl = next((frames[j]['target']['plate'] for j in range(i, max(0, i - 30), -1)
               if frames[j].get('target') and frames[j]['target'].get('plate')), None)
    if pl:
        c = to_odom((pl['x'], pl['y']), pose_of(sd[0]))
        side_plate = (c, math.radians(pl['axis_deg']) - pose_of(sd[0])[2])   # 縦板の向きは機体の向きを引いて固定
    side_goal = next(((float(r['goal_x']), float(r['goal_y'])) for r in sd if r['goal_x'] != 'nan'), None)

ff = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{W}x{H}', '-r', str(a.fps),
                       '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', a.out], stdin=subprocess.PIPE)
cache = {}
n = int((t1 - t0) * a.fps)
for k in range(n):
    t = t0 + k / a.fps
    st = {'t': t - t0, 'footer': f"記録の再生: {time.strftime('%Y-%m-%d %H:%M', time.localtime(t0))} の実走行(画像と点群は約1秒ごとの記録)"}
    i = last(it, t)
    if i is not None:
        if cache.get('img_i') != i:
            cache['img_i'], cache['img'] = i, cv2.imread(ifs[i])
            j = last(ft, it[i])                      # 画像を保存した時点の検出結果を枠に使う
            cache['img_tg'] = frames[j].get('target') if j is not None and it[i] - ft[j] < 0.3 else None
        st['image'] = cache['img']
    i = last(ct, t)
    if i is not None:
        if cache.get('cl_i') != i:
            c = np.load(cfs[i])[:, :3]
            cache['cl_i'], cache['cl'], cache['fl'] = i, c, fit_floor(c)
        st['cloud'], st['floor'] = cache['cl'], cache['fl']
    j = last(ft, t)
    tg = frames[j].get('target') if j is not None and t - ft[j] < 0.3 else None
    in_side = bool(sd) and t >= stt[0]
    if in_side:
        r = sd[min(last(stt, t), len(sd) - 1)]
        done = t > stt[-1]
        pose = pose_of(r)
        st.update(phase=4 if done else 3, ctrl_state='横付け完了' if done else '横付け: ' + r['state'],
                  vx=0.0 if done else float(r['vx']), wz=0.0 if done else float(r['wz']), goal_label='横付けの停止位置')
        if side_goal:
            st['goal'] = to_body(side_goal, pose)
        if side_plate:
            c = to_body(side_plate[0], pose)
            st['plate'] = {'x': c[0], 'y': c[1], 'axis_deg': math.degrees(side_plate[1] + pose[2])}
        e = min(last(stt, t), len(sd) - 1)
        st['trail'] = [to_body(pose_of(q)[:2], pose) for q in sd[:e + 1:4]]
        st['plan_text'] = a.plan or 'カメラは使わず、走行距離と向き\n(機体の内部推定)で移動'
        tg_draw = None                       # 横を向くと部材は見えない(計画の位置を描く)
    else:
        i = last(tt, t)
        r = tr[i] if i is not None else None
        reached = r is not None and (r['state'] == '完了' or t > tt[-1])
        st.update(phase=0 if r is None else 2 if reached else 1,
                  ctrl_state='接近の開始待ち' if r is None else '到達(正面で停止)' if reached else '接近: ' + r['state'],
                  vx=0.0 if r is None or t > tt[-1] else float(r['vx']), wz=0.0 if r is None or t > tt[-1] else float(r['wz']),
                  goal_label=f'正面の停止位置(部材から {a.standoff:.2f}m)')
        st['plan_text'] = f'部材の方を向く → 直進\n→ 部材の {a.standoff:.2f}m 手前で停止'
        tg_draw = tg
        if tg and tg.get('dist') is not None:
            p = np.array([0.333 + tg['dist'] * math.cos(tg['bearing']), tg['dist'] * math.sin(tg['bearing'])])
            st['goal'] = tuple(p * max(0.0, 1 - a.standoff / np.hypot(*p)))
            if tg.get('plate'):
                st['plate'] = tg['plate']
    st['target'] = tg_draw if tg_draw is not None else (tg if in_side else None)
    if st.get('image') is not None:
        st['show_box'] = False
        if cache.get('img_tg') is not None and st['target'] is not None:
            st['target'] = dict(st['target'], box=cache['img_tg']['box'])
            st['show_box'] = True
    ff.stdin.write(render(st).tobytes())
ff.stdin.close()
ff.wait()
print('書き出し:', a.out)
