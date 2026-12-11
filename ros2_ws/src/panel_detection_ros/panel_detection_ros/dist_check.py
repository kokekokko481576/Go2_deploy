"""検出ノードの距離を巻尺と突き合わせるための記録ツール(機体には何も送らない)。

検出ノード(panel_detector_node)を起動した状態で実行する。Enter を押すたびに3秒間の診断を集めて
中央値を表示し、巻尺の値を入力すると差を出して CSV に1行追記する。

  ros2 run panel_detection_ros panel_dist_check --ros-args -p label:=stand

CSV: ~/panel_detect/logs/dist_check_<日付>.csv
"""
import csv
import os
import statistics
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from std_msgs.msg import String


def med(rows, key):
    v = [float(r[key]) for r in rows if r.get(key)]
    return statistics.median(v) if v else None


def fmt(v, unit='', nd=2):
    return '--' if v is None else f'{v:.{nd}f}{unit}'


def main():
    rclpy.init()
    node = Node('panel_dist_check')
    node.declare_parameter('label', 'stand')     # 姿勢などのメモ(stand / lie)
    node.declare_parameter('topic', '/panel_detector_node/diagnostics')
    node.declare_parameter('seconds', 3.0)
    label = node.get_parameter('label').value
    secs = node.get_parameter('seconds').value
    rows = []
    node.create_subscription(DiagnosticArray, node.get_parameter('topic').value,
                             lambda m: rows.append({k.key: k.value for k in m.status[0].values}), 20)
    snap_pub = node.create_publisher(String, '/panel_detector_node/snapshot', 5)
    n_snap = 0
    path = os.path.expanduser(time.strftime('~/panel_detect/logs/dist_check_%Y%m%d.csv'))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    new = not os.path.exists(path)
    cols = ['time', 'label', 'frames', 'detected', 'conf', 'bearing_deg', 'dist_lidar', 'dist_ground', 'lidar_points',
            'cam_height', 'body_pitch_up_deg', 'tape_m', 'lidar_minus_tape', 'snapshot']
    print(f'記録先: {path}  (姿勢のメモ: {label})')
    try:
        with open(path, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(cols)
            while True:
                s = input('\n鋼板を置いて離れたら Enter(q で終了): ').strip().lower()
                if s == 'q':
                    break
                rows.clear()
                n_snap += 1
                snap = time.strftime(f'{label}_%H%M%S_{n_snap:02d}')
                t0 = time.time()
                sent = False
                while time.time() - t0 < secs:
                    rclpy.spin_once(node, timeout_sec=0.1)
                    if not sent and time.time() - t0 > secs / 2:   # 途中で1回、画像と点群を保存させる
                        snap_pub.publish(String(data=snap))
                        sent = True
                if not rows:
                    print('  診断が届いていません。検出ノードが動いているか、同じ export をしたかを確認してください')
                    continue
                det = [r for r in rows if r.get('detected') == 'true']
                r = {k: med(det, k) for k in ('conf', 'bearing_deg', 'dist_lidar', 'dist_ground', 'lidar_points')}
                h, pitch = med(rows, 'cam_height'), med(rows, 'body_pitch_up_deg')
                print(f'  検出 {len(det)}/{len(rows)} フレーム  信頼度 {fmt(r["conf"])}  方位 {fmt(r["bearing_deg"], "度", 1)}')
                print(f'  LiDAR(縦板まで) {fmt(r["dist_lidar"], "m")}  点数 {fmt(r["lidar_points"], "", 0)}   '
                      f'床面仮定(手前の縁) {fmt(r["dist_ground"], "m")}')
                print(f'  カメラ高さ {fmt(h, "m")}  機首上げ {fmt(pitch, "度", 1)}')
                tape = input('  巻尺の値 [m](レンズ→縦板の手前の面。測らないなら空のまま Enter): ').strip()
                try:
                    tape = float(tape)
                except ValueError:
                    tape = None
                diff = None if tape is None or r['dist_lidar'] is None else r['dist_lidar'] - tape
                if diff is not None:
                    print(f'  LiDAR − 巻尺 = {diff:+.2f}m')
                w.writerow([time.strftime('%H:%M:%S'), label, len(rows), len(det)]
                           + [('' if v is None else round(v, 3)) for v in
                              (r['conf'], r['bearing_deg'], r['dist_lidar'], r['dist_ground'], r['lidar_points'], h, pitch, tape, diff)] + [snap])
                f.flush()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print(f'\n記録: {path}')


if __name__ == '__main__':
    main()
