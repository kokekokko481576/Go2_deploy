"""正面で止まった位置から鋼板に横付けする(旋回 → 直進 → 旋回 [→ 直進])。**機体が歩く。** 2026-12-03

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 購読 | /panel_detector_node/plate | std_msgs/String(JSON) | 縦板の位置と向き(検出ノード) |
| 購読 | /sportmodestate | unitree_go/SportModeState | 位置と向き(走行距離・旋回角を測る) |
| 購読 | /utlidar/cloud_base | sensor_msgs/PointCloud2 | 近づきすぎの監視と、横付け後の測定 |
| 購読 | ~/enable | std_msgs/Bool | true で開始、false で停止 |
| 配信 | cmd_vel_raw | geometry_msgs/Twist | 速度指令(安全フィルタ → ブリッジ → 機体)。dry_run では出さない |
| 配信 | ~/state | std_msgs/String | いまの区間 |

## 動き

1. 計画: 有効化された時点の縦板の位置・向き(直近2秒の中央値)から plan_side_approach で動きを決める。
   立位でない、向き・位置がばらついている、計画に注意がある、のどれかなら**動かずに終わる**。
2. 旋回1 → 静止 → 直進 → 静止 → 旋回2 → 静止 (→ 直進 → 静止)。
   **カメラは使わない**(横を向くと鋼板が見えない)。回った角度と進んだ距離は /sportmodestate で測る。
   目標は開始時の位置を基準に固定し、区間ごとに「いまの位置から目標まで」を計算し直す(前の区間の誤差を持ち越さない)。
3. 横付け後、点群を2秒集めて左右の縦板までの距離・向きを測り、結果を出して終わる(やり直しは自動ではしない)。

## 止まる条件(どれも速度0を出して無効になる)

- ~/enable に false / 最大時間 / 区間ごとの制限時間
- /sportmodestate が 0.3秒途絶えた、向きが1周期で30度以上跳ねた
- 進めと指令しているのに位置が1.5秒で3cmも動かない(9/14 に位置が凍結したことがある)
- 機体中心から guard_radius 以内に床から0.20m以上の物、または足元(前後±0.38m・左右±0.24m)に低い物が現れた(点群で監視)
- 点群が 1秒途絶えた(require_cloud:=true のとき)

## 既定値の根拠と未確認

- 行き過ぎの見込みは 12/3 の実走行1本(旋回2回・直進1回)の実測に合わせた。本数が少ない
- 12/3 07:58 に実機で1本通した(すき間0.35m狙い、直行)。斜めから・進入線つき・すき間0.20m は未走行
- /sportmodestate の位置の精度は未測定。旋回中は機体が数cm 引きずられる(9/8 Gazebo で 7cm前・8cm横)
"""
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String

from panel_detection_ros.panel_core import fit_floor, floor_z_at
from panel_detection_ros.plate_pose import CLOUD_X_SHIFT, fit_line, plan_side_approach, plan_text, plate_side, side_gap


def wrap(a):
    return math.remainder(a, 2 * math.pi)


class SideApproach(Node):
    def __init__(self):
        super().__init__('side_approach_node')
        d = self.declare_parameter
        d('dry_run', True)
        d('side_distance', 0.64)          # 横付けしたときの機体中心→縦板[m]。足の列0.142 + すき間 + 縁→縦板
        d('plate_on', 'auto')             # right | left | auto(旋回の合計が小さい側)
        d('lead_in', 0.0)                 # 鋼板に沿った最後の直進[m]。0 なら横付け位置へ直行してその場で回る
        d('along', 0.0)
        d('edge_to_plate', 0.15)
        d('wz', 0.60)
        d('vx', 0.35)
        # 行き過ぎ分だけ手前で指令を切る量。12/3 の実走行1本目(side_trace_1203_0758.csv)の実測:
        #   旋回 0.60rad/s は実際 16〜23度/秒、指令を切った後に回るのは 1.1〜1.4度(2回)。当初 6.9度(接近制御の値)に
        #   していたら 5.4度・6.5度足りずに止まり、直進の向きがずれて横に 0.11m 外した
        #   直進 0.35 は実際 0.20m/s、指令を切った後に進むのは 0.06m(1回)
        d('turn_lead_deg', 2.0)
        d('stop_lead', 0.06)
        d('min_turn_deg', 8.0)            # これより小さい旋回はしない(最低速度で回すと行き過ぎるほうが大きい)
        d('min_drive', 0.12)              # これより短い直進はしない
        d('settle_time', 1.0)
        d('max_runtime', 60.0)
        d('guard_radius', 0.42)           # 機体中心からこの距離以内に物(床より高い点)が出たら止まる[m]
        d('guard_points', 10)
        d('require_cloud', True)
        d('gap_tolerance', 0.10)          # 横付け後の合否: すき間の誤差[m]
        d('angle_tolerance_deg', 12.0)    # 横付け後の合否: 平行からのずれ
        d('plate_topic', '/panel_detector_node/plate')
        d('odom_topic', '/sportmodestate')
        d('cloud_topic', '/utlidar/cloud_base')
        d('trace_csv', '')
        g = lambda k: self.get_parameter(k).value
        self.p = {k: g(k) for k in ('dry_run', 'side_distance', 'plate_on', 'lead_in', 'along', 'edge_to_plate', 'wz', 'vx',
                                    'stop_lead', 'min_drive', 'settle_time', 'max_runtime', 'guard_radius', 'guard_points',
                                    'require_cloud', 'gap_tolerance')}
        self.turn_lead = math.radians(g('turn_lead_deg'))
        self.min_turn = math.radians(g('min_turn_deg'))
        self.ang_tol = g('angle_tolerance_deg')

        self.enabled = False
        self.state = '待機'
        self.plate, self.plate_rx = None, 0.0
        self.odom, self.odom_rx = None, 0.0      # (x, y, yaw 連続値)
        self.clouds = []                         # [(時刻, Nx3)]
        self.lock = threading.Lock()
        self.steps, self.step_i = [], 0
        self.t_state = self.t_start = 0.0
        self.move_ref = None
        self.trace = None
        if g('trace_csv'):
            self.trace = open(os.path.expanduser(g('trace_csv')), 'w')
            self.trace.write('t,state,x,y,yaw_deg,goal_x,goal_y,vx,wz,guard_points\n')

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_raw', 10)
        self.state_pub = self.create_publisher(String, '~/state', 10)
        self.create_subscription(String, g('plate_topic'), self.on_plate, 10)
        self.create_subscription(Bool, '~/enable', self.on_enable, 10)
        from unitree_go.msg import SportModeState
        self.create_subscription(SportModeState, g('odom_topic'), self.on_odom, 10)
        self.cloud_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(PointCloud2, g('cloud_topic'), self.on_cloud, qos_profile_sensor_data,
                                 callback_group=self.cloud_group)
        self.create_timer(0.05, self.tick, callback_group=MutuallyExclusiveCallbackGroup())
        gap = side_gap(self.p['side_distance'], self.p['edge_to_plate'])
        self.get_logger().info(
            f"横付け 準備完了  機体中心→縦板 {self.p['side_distance']:.2f}m(足の列→部材の縁 {gap:.2f}m)  "
            f"鋼板の側={self.p['plate_on']}  最後の直進 {self.p['lead_in']:.2f}m  "
            + ('[dry_run] 計画を表示するだけで cmd_vel_raw は出しません' if self.p['dry_run'] else '[実走行] cmd_vel_raw を出します')
            + '  enable=False(~/enable に true を送るまで動きません)')

    # ---- 入力 ----
    def on_plate(self, m):
        self.plate, self.plate_rx = json.loads(m.data), time.time()

    def on_odom(self, m):
        q = m.imu_state.quaternion          # w, x, y, z
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]))
        now = time.time()
        if self.odom is not None:
            dy = wrap(yaw - self.odom[2])
            if abs(dy) > math.radians(30) and now - self.odom_rx < 0.2:
                self.stop(f'向きが1周期で {math.degrees(dy):.0f}度 跳ねた')
                return
            yaw = self.odom[2] + dy         # 連続値で持つ(±180度をまたいでも差が取れる)
        self.odom, self.odom_rx = (float(m.position[0]), float(m.position[1]), yaw), now

    def on_cloud(self, m):
        from sensor_msgs_py import point_cloud2 as pc2
        r = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = np.stack([r['x'], r['y'], r['z']], 1).astype(np.float32)
        now = time.time()
        with self.lock:
            self.clouds.append((now, pts))
            self.clouds = [c for c in self.clouds if now - c[0] <= 2.5]

    def on_enable(self, m):
        if m.data and not self.enabled:
            self.begin()
        elif not m.data and self.enabled:
            self.stop('外部からの停止指示')

    # ---- 計画 ----
    def begin(self):
        now = time.time()
        pl = self.plate
        why = None
        if pl is None or now - self.plate_rx > 0.5:
            why = '縦板の位置が届いていない(鋼板を検出していて LiDAR の距離が出ている必要がある)'
        elif not pl.get('standing', False):
            why = '立位でない'
        elif pl['samples'] < 10 or pl['axis_spread_deg'] > 14.0 or pl['pos_spread'] > 0.08:
            why = (f"縦板の向き・位置がばらついている(向き±{pl['axis_spread_deg'] / 2:.0f}度、位置{pl['pos_spread'] * 100:.0f}cm、"
                   f"{pl['samples']}回)。静止して2秒待ってからやり直す")
        elif self.odom is None or now - self.odom_rx > 0.3:
            why = '/sportmodestate が届いていない'
        if why:
            self.get_logger().error(f'開始しません: {why}')
            return
        P = self.p
        # 縦板の向きは、ここで貯めてある点群2秒ぶんで当てはめ直す。検出ノードの値は0.5秒ぶんの当てはめの中央値で、
        # 写る縦板が短い(0.28m)と1回ごとに0〜11度、2秒の中央値でも3〜8度と揺れた(12/3 08:31。2秒ぶんまとめると5〜8.5度)
        axis, how = pl['axis_deg'], '検出ノードの中央値'
        ref = self.refine_axis(pl)
        if ref is not None:
            if abs(ref[0] - pl['axis_deg']) > 10.0:
                self.get_logger().error(f"開始しません: 縦板の向きが2通りの求め方で食い違う(点群2秒 {ref[0]:+.1f}度、"
                                        f"検出ノード {pl['axis_deg']:+.1f}度)")
                return
            axis, how = ref[0], f'点群2秒・{ref[1]}点'
        self.get_logger().info(f"縦板の向き {axis:+.1f}度({how}。検出ノードの中央値 {pl['axis_deg']:+.1f}度、幅 {pl['axis_spread_deg']:.0f}度)")
        pl = dict(pl, axis_deg=axis)
        plan = plan_side_approach(pl['x'], pl['y'], pl['axis_deg'], P['side_distance'], P['plate_on'], P['lead_in'],
                                  P['along'], edge_to_plate=P['edge_to_plate'])
        self.get_logger().info(f"縦板 中心({pl['x']:.2f},{pl['y']:+.2f}) 向き{pl['axis_deg']:+.1f}度 | 計画 {plan_text(plan)}")
        if not plan['ok']:
            self.get_logger().error('開始しません: 計画に注意がある')
            return
        if P['dry_run']:
            self.get_logger().info('[dry_run] ここまで。機体は動かしません')
            return
        # 目標を、開始時の位置を基準にした固定の座標(オドメトリの座標)に直す
        x0, y0, yaw0 = self.odom
        c, s = math.cos(yaw0), math.sin(yaw0)
        to_odom = lambda q: (x0 + c * q[0] - s * q[1], y0 + s * q[0] + c * q[1])
        self.plan = plan
        self.goal_h = yaw0 + math.radians(plan['heading_deg'])
        self.steps = [('drive', to_odom(plan['entry']), '横付け位置へ' if P['lead_in'] < 0.05 else '進入点へ')]
        if P['lead_in'] >= 0.05:
            self.steps.append(('turn', self.goal_h, '鋼板と平行に'))
            self.steps.append(('drive', to_odom(plan['goal']), '鋼板に沿って'))
        self.steps.append(('turn', self.goal_h, '鋼板と平行に'))
        self.step_i, self.sub = 0, 'aim'
        self.enabled, self.t_start = True, now
        self.enter('計画済み')
        self.get_logger().info('有効化されました。横付けを開始します。')

    def refine_axis(self, pl, radius=0.40, bias=0.20, cam=(0.333, 0.0)):
        """貯めてある点群2秒ぶんで、縦板の向き(plate_front と同じ定義)を当てはめ直す。戻り値 (度, 点数) か None。"""
        now = time.time()
        with self.lock:
            cl = [c[1] for c in self.clouds if now - c[0] <= 2.0]
        if len(cl) < 10:
            return None
        pts = np.concatenate(cl)
        floor = fit_floor(pts)
        if floor is None:
            return None
        cam = np.array(cam)
        ray = np.array([pl['x'], pl['y']]) - cam
        ray /= np.hypot(*ray)
        raw = np.array([pl['x'], pl['y']]) + ray * bias          # 補正前の点群での位置
        hz = pts[:, 2] - floor_z_at(floor, pts[:, 0], pts[:, 1])
        m = (hz >= 0.06) & (hz <= 0.25) & (np.hypot(pts[:, 0] - raw[0], pts[:, 1] - raw[1]) <= radius)
        if m.sum() < 60:
            return None
        q = pts[m][:, :2] - cam
        r = np.hypot(q[:, 0], q[:, 1])
        f = fit_line(cam + q * ((r - bias) / r)[:, None], min_points=60)
        if f is None:
            return None
        dx, dy = f['d']
        if dy < 0:
            dx, dy = -dx, -dy
        return math.degrees(math.atan2(dx, dy)), f['n']

    # ---- 制御 ----
    def enter(self, name):
        self.state, self.t_state, self.move_ref = name, time.time(), None
        self.state_pub.publish(String(data=name))
        self.get_logger().info(f'== {name} ==')

    def publish(self, vx, wz):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        if not self.p['dry_run']:
            self.cmd_pub.publish(t)

    def stop(self, reason, error=True):
        if not self.enabled:
            return
        self.enabled = False
        for _ in range(3):
            self.publish(0.0, 0.0)
        self.state = '待機'
        (self.get_logger().error if error else self.get_logger().warn)(f'停止しました: {reason}')

    def guard(self):
        """機体のすぐそばに床より高い点がまとまってあるか。戻り値: 点数(見られなければ None)。"""
        now = time.time()
        with self.lock:
            cl = [c[1] for c in self.clouds if now - c[0] <= 0.5]
            newest = self.clouds[-1][0] if self.clouds else 0.0
        if not cl or now - newest > 1.0:
            return None
        pts = np.concatenate(cl)
        floor = fit_floor(pts)
        if floor is None:
            return None
        hz = pts[:, 2] - floor_z_at(floor, pts[:, 0], pts[:, 1])
        # 点群の x は約0.19m 前へずれているので、機体中心からの位置に直してから見る
        # (直す前は、前方の物を実際より0.19m遠くに見ていた。12/3 08:57 は前方0.5〜0.6mに壁状の物があった)
        px, py = pts[:, 0] - CLOUD_X_SHIFT, pts[:, 1]
        r = np.hypot(px, py)
        # 胴体に当たる高さの物(床から0.20m以上)は半径 guard_radius の円で、足に当たる低い物は足元の範囲だけで見る。
        # 12/3 08:52: 高さを分けずに円で見ていたとき、機体の右0.25〜0.41m・高さ0.06〜0.16mの点(13点)で旋回の途中に
        # 止まった。鋼板の縦板(高さ約0.1m)は胴体の下を通るので、足元の範囲の外なら当たらない
        tall = int(((hz >= 0.20) & (hz <= 0.6) & (r <= self.p['guard_radius'])).sum())
        low = int(((hz >= 0.06) & (hz < 0.20) & (np.abs(px) <= 0.38) & (np.abs(py) <= 0.24)).sum())
        # 直進中は、進む先(機体中心から前0.65mまで、左右±0.25m)にある胴体の高さの物も見る
        ahead = 0
        if self.state.startswith('直進'):
            ahead = int(((hz >= 0.20) & (hz <= 0.6) & (px > 0) & (px <= 0.65) & (np.abs(py) <= 0.25)).sum())
        return max(tall, low, ahead)

    def tick(self):
        if not self.enabled:
            return
        now = time.time()
        P = self.p
        if now - self.t_start > P['max_runtime']:
            return self.stop(f"最大時間 {P['max_runtime']:.0f}s を超えた")
        if now - self.odom_rx > 0.3:
            return self.stop('/sportmodestate が 0.3s 途絶えた')
        gp = self.guard()
        if gp is None and P['require_cloud']:
            return self.stop('点群が届いていない(近づきすぎを監視できない)')
        if gp is not None and gp >= P['guard_points'] and self.state != '横付け後の測定':
            return self.stop(f"機体のすぐそばに物がある({gp}点。胴体の高さなら {P['guard_radius']:.2f}m 以内、低い物なら足元)")
        x, y, yaw = self.odom
        vx = wz = 0.0
        gx = gy = float('nan')

        if self.step_i >= len(self.steps):
            return self.measure(now)
        kind, target, label = self.steps[self.step_i]
        if kind == 'drive':
            gx, gy = target
            dx, dy = gx - x, gy - y
            dist = math.hypot(dx, dy)
            if self.sub == 'aim':                 # 目標の方を向く
                err = wrap(math.atan2(dy, dx) - yaw)
                if dist < P['min_drive']:
                    self.get_logger().info(f'{label}: 残り {dist:.2f}m。直進を省く')
                    self.next_step()
                elif self.turning(f'旋回({label})', err, now):
                    self.sub = 'go'
                else:
                    wz = math.copysign(P['wz'], err) if self.state.startswith('旋回') else 0.0
            elif self.sub == 'go':
                # 進行方向に残っている距離(横ずれは直さない)
                along = dx * math.cos(yaw) + dy * math.sin(yaw)
                if self.state != f'直進({label})':
                    if self.settled(now):
                        self.enter(f'直進({label})')
                        self.move_ref = (now, x, y)
                        self.drive_limit = min(25.0, along / 0.12 + 6.0)
                        self.get_logger().info(f'{label}: 直進 {along:.2f}m(横ずれ {dx * -math.sin(yaw) + dy * math.cos(yaw):+.2f}m)')
                elif along <= P['stop_lead']:
                    self.enter('静止待ち')
                    self.sub = 'done'
                else:
                    vx = P['vx']
                    if now - self.t_state > self.drive_limit:
                        return self.stop('直進が制限時間を超えた')
                    t0, rx, ry = self.move_ref
                    if now - t0 > 1.5:
                        if math.hypot(x - rx, y - ry) < 0.03:
                            return self.stop('進めと指令しているのに位置が 1.5s で 3cm も動かない(位置の凍結か、歩けていない)')
                        self.move_ref = (now, x, y)
            elif self.settled(now):
                self.get_logger().info(f'{label}: 着いた。目標まで残り {math.hypot(gx - x, gy - y):.2f}m')
                self.next_step()
        else:
            err = wrap(target - yaw)
            if self.sub != 'done':
                if self.turning(f'旋回({label})', err, now):
                    self.sub = 'done'
                else:
                    wz = math.copysign(P['wz'], err) if self.state.startswith('旋回') else 0.0
            elif self.settled(now):
                self.get_logger().info(f'{label}: 回り終えた。目標の向きまで残り {math.degrees(err):+.1f}度')
                self.next_step()
        self.publish(vx, wz)
        if self.trace is not None:
            self.trace.write(f'{now:.3f},{self.state},{x:.3f},{y:.3f},{math.degrees(yaw):.1f},{gx:.3f},{gy:.3f},{vx:.2f},{wz:.2f},'
                             f'{"" if gp is None else gp}\n')
            self.trace.flush()

    def turning(self, name, err, now):
        """旋回の1周期。回り終えた(か、回る必要が無い)ら True。回っている間は self.state が name。"""
        if self.state != name and self.state != '静止待ち(旋回後)':
            if abs(err) < self.min_turn:
                return True
            if not self.settled(now):
                return False
            self.enter(name)
            self.turn_t0, self.turn_limit = now, min(30.0, abs(err) / 0.15 + 8.0)
            self.get_logger().info(f'{name}: {math.degrees(err):+.0f}度')
            return False
        if self.state == name:
            if abs(err) <= self.turn_lead:
                self.enter('静止待ち(旋回後)')
            elif now - self.turn_t0 > self.turn_limit:
                self.stop('旋回が制限時間を超えた')
            return False
        if self.settled(now):                     # 静止待ち(旋回後)
            if abs(err) > math.radians(15):       # 大きく残ったらもう一度(行き過ぎ・足りない)
                self.enter(name)
                self.turn_t0, self.turn_limit = now, min(30.0, abs(err) / 0.15 + 8.0)
                self.get_logger().info(f'{name}: 残り {math.degrees(err):+.0f}度。もう一度回る')
                return False
            return True
        return False

    def settled(self, now):
        return now - self.t_state >= self.p['settle_time']

    def next_step(self):
        self.step_i += 1
        self.sub = 'aim'
        self.enter('静止待ち')

    def measure(self, now):
        """横付け後、点群を2秒集めて縦板までの距離と向きを測る。"""
        if self.state != '横付け後の測定':
            self.enter('横付け後の測定')
            self.publish(0.0, 0.0)
            return
        self.publish(0.0, 0.0)
        if now - self.t_state < 2.2:
            return
        with self.lock:
            cl = [c[1] for c in self.clouds if now - c[0] <= 2.0]
        P = self.p
        msg = '点群が無く測れなかった'
        if cl:
            pts = np.concatenate(cl)
            floor = fit_floor(pts)
            want = self.plan['plate_on']
            for side, name in ((-1, 'right'), (1, 'left')):
                r = plate_side(pts, floor, side) if floor is not None else None
                if name != want:
                    continue
                if r is None or r['res'] > 0.03:
                    msg = f"鋼板が来るはずの側({'右' if want == 'right' else '左'})に縦板が見つからない"
                else:
                    gap, want_gap = side_gap(r['dist'], P['edge_to_plate']), side_gap(P['side_distance'], P['edge_to_plate'])
                    ok = abs(r['dist'] - P['side_distance']) <= P['gap_tolerance'] and abs(r['rel_deg']) <= self.ang_tol
                    msg = (f"{'合格' if ok else '範囲外'}: 機体中心→縦板 {r['dist']:.2f}m(狙い {P['side_distance']:.2f}m)  "
                           f"足の列→部材の縁 {gap:.2f}m(狙い {want_gap:.2f}m)  平行からのずれ {r['rel_deg']:+.1f}度  "
                           f"縦板の見えた範囲 x {r['x0']:+.2f}〜{r['x1']:+.2f}m  {r['n']}点")
        self.enabled = False
        self.state = '待機'
        self.get_logger().warn(f'横付け完了。{msg}')


def main():
    rclpy.init()
    node = SideApproach()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish(0.0, 0.0)
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
