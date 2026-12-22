"""横付けのための確認ツール2つ(**どちらも機体には何も送らない**)。2026-12-03

panel_side_plan : 検出ノードが出す縦板の位置・向き(~/plate)から、横付けまでの動きを計算して表示するだけ。
    正面で止まった状態で実行し、表示される動き(旋回→直進→旋回)が妥当かを見る。

      ros2 run panel_detection_ros panel_side_plan --ros-args -p side_distance:=0.64

    side_distance: 横付けしたときの機体中心から縦板までの距離[m]。
        = 足の列 0.142 + すき間(足の列→部材の縁) + 部材の縁→縦板(edge_to_plate、既定 0.15)
        すき間 0.35m なら 0.64、0.20m なら 0.49

panel_side_check: 機体の横にある縦板までの距離と向きを点群から測って表示する(検出ノードは要らない)。
    横付けした状態で実行する。巻尺との突き合わせ、横付け後の合否判定に使う。

      ros2 run panel_detection_ros panel_side_check --ros-args -p seconds:=3.0 -p save:=true

    記録: ~/panel_detect/logs/side_check_<日付>.csv、save:=true なら点群を ~/panel_detect/data/side_check/ に保存
"""
import csv
import json
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from panel_detection_ros.panel_core import fit_floor
from panel_detection_ros.plate_pose import plan_side_approach, plan_text, plate_side, side_gap


def plan_main():
    rclpy.init()
    n = Node('panel_side_plan')
    d = n.declare_parameter
    d('side_distance', 0.64)
    d('plate_on', 'auto')              # right | left | auto(旋回の合計が小さい側)
    d('lead_in', 0.0)
    d('along', 0.0)
    d('edge_to_plate', 0.15)
    d('plate_topic', '/panel_detector_node/plate')
    g = lambda k: n.get_parameter(k).value
    last = {'msg': None, 'rx': 0.0}

    def cb(m):
        last['msg'], last['rx'] = json.loads(m.data), time.time()

    n.create_subscription(String, g('plate_topic'), cb, 10)
    side = {'right': '右', 'left': '左'}.get(g('plate_on'), '左右どちらか(旋回が小さい側)')
    gap = side_gap(g('side_distance'), g('edge_to_plate'))
    print(f"横付けの計画(表示のみ)。鋼板を機体の{side}に、機体中心から縦板まで {g('side_distance'):.2f}m"
          f"(足の列から部材の縁まで {gap:.2f}m)、最後の直進 {g('lead_in'):.2f}m", flush=True)

    def tick():
        m = last['msg']
        if m is None or time.time() - last['rx'] > 1.0:
            print('  縦板の位置がまだ届いていません(検出ノードが動いているか、鋼板が見えているか、LiDAR の距離が出ているか)', flush=True)
            return
        p = plan_side_approach(m['x'], m['y'], m['axis_deg'], g('side_distance'), g('plate_on'), g('lead_in'), g('along'),
                               edge_to_plate=g('edge_to_plate'))
        warn = []
        if not m.get('standing', True):
            warn.append('伏せ(距離の補正が立位と違う。計画は立位で見ること)')
        if m['axis_spread_deg'] > 6.0:
            warn.append(f"向きがばらついている(±{m['axis_spread_deg'] / 2:.0f}度。静止して2秒待つ)")
        if m['pos_spread'] > 0.08:
            warn.append(f"位置がばらついている({m['pos_spread'] * 100:.0f}cm)")
        print(f"  縦板 中心({m['x']:.2f},{m['y']:+.2f}) 向き{m['axis_deg']:+.1f}度 距離{m['dist']:.2f}m | {plan_text(p)}"
              + (''.join(f'  [確認] {w}' for w in warn)), flush=True)

    n.create_timer(1.0, tick)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


def check_main():
    rclpy.init()
    n = Node('panel_side_check')
    d = n.declare_parameter
    d('seconds', 3.0)
    d('cloud_topic', '/utlidar/cloud_base')
    d('edge_to_plate', 0.15)
    d('save', False)
    d('label', '')
    g = lambda k: n.get_parameter(k).value
    from sensor_msgs_py import point_cloud2 as pc2
    buf, t0 = [], time.time()

    def cb(m):
        r = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        p = np.stack([r['x'], r['y'], r['z']], 1).astype(np.float32)
        buf.append(np.column_stack([p, np.full(len(p), time.time() - t0, np.float32)]))

    n.create_subscription(PointCloud2, g('cloud_topic'), cb, qos_profile_sensor_data)
    while time.time() - t0 < g('seconds') + 0.5:
        rclpy.spin_once(n, timeout_sec=0.1)
    if not buf:
        print('点群が届きませんでした(機体の電源、env_real.sh の source を確認)')
        return
    a = np.concatenate(buf)
    pts = a[:, :3]
    floor = fit_floor(pts)
    if floor is None:
        print('床の当てはめができませんでした')
        return
    cam_h = 0.035 - (floor[2] + floor[0] * 0.333)
    print(f"点群 {len(buf)}回・{len(a)}点、カメラ高さ {cam_h:.2f}m({'立位' if cam_h >= 0.28 else '伏せ'})")
    rows = []
    for side, name in ((1, '左'), (-1, '右')):
        r = plate_side(pts, floor, side)
        if r is None or r['res'] > 0.03:
            print(f'  {name}: 縦板らしい直線は見つからない')
            continue
        each = [plate_side(pts[(a[:, 3] >= t) & (a[:, 3] < t + 0.5)], floor, side) for t in np.arange(0, g('seconds'), 0.5)]
        dd = [e['dist'] for e in each if e]
        gap = side_gap(r['dist'], g('edge_to_plate'))
        print(f"  {name}: 機体中心→縦板 {r['dist']:.3f}m(0.5秒ごと {min(dd):.3f}〜{max(dd):.3f})  "
              f"足の列→部材の縁 {gap:.2f}m(縁→縦板を {g('edge_to_plate'):.2f}m として)  "
              f"向き {r['rel_deg']:+.1f}度(0=平行、正=前側が左へ)  見えた範囲 x {r['x0']:+.2f}〜{r['x1']:+.2f}m  {r['n']}点")
        rows.append([time.strftime('%H:%M:%S'), g('label'), name, f"{r['dist']:.3f}", f'{gap:.3f}', f"{r['rel_deg']:.1f}",
                     f"{r['x0']:.2f}", f"{r['x1']:.2f}", r['n'], f'{cam_h:.3f}'])
    log = os.path.expanduser(time.strftime('~/panel_detect/logs/side_check_%Y%m%d.csv'))
    new = not os.path.exists(log)
    with open(log, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['time', 'label', 'side', 'dist_center_to_plate', 'gap_foot_to_edge', 'rel_deg', 'x0', 'x1', 'points', 'cam_height'])
        w.writerows(rows)
    if g('save'):
        sd = os.path.expanduser('~/panel_detect/data/side_check')
        os.makedirs(sd, exist_ok=True)
        fn = os.path.join(sd, time.strftime('side_%m%d_%H%M%S') + (f"_{g('label')}" if g('label') else '') + '.npy')
        np.save(fn, a)
        print(f'  点群を保存: {fn}')
