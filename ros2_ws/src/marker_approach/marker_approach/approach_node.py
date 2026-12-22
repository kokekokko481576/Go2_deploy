"""マーカーに正対して所定の距離まで近づく接近制御（計画書の追M4 最終アプローチ相当）。

制御則そのものは `turn_drive_turn.py` にある（ROS非依存。`tools/sim_approach.py` で
実機なしに検証できる）。**制御則を直すときはあちらを読むこと。** このノードの仕事は

  1. マーカー姿勢(PoseStamped) を base_link 座標系の位置と法線に直す
  2. 安全（見失い・近づきすぎ・時間切れ・dry_run・enable）を見る
  3. 制御則を1周期まわして `cmd_vel_raw` に出す

出力は `cmd_vel_raw`。**必ず cmd_vel_safety を挟んでからドライバへ渡すこと**
（速度・加速度クランプとウォッチドッグはあちらの責務。ここでは重複して持たない）。

**vy（横移動）は一切出さない。** Go2は横移動がほとんど効かないどころか、
混ぜると前進そのものが止まる（vy=0.15の実効率1.3%、vy=-0.056で前進が停止）。
前身は vx/vy/wz を同時に出す全方向制御だったが、この事実により作り直した。

## 安全

- 既定では **enabled=False**。`~/enable` に True を送るまで速度を出さない
- マーカーを lost_timeout 秒見失ったら停止し、**enabled を False に落とす**（自動再開しない）
- min_distance より近づいたら停止
- max_runtime を超えたら停止
- dry_run=True（既定）のときは cmd_vel_raw を出さず、計算結果をログに出すだけ
- 現在の区間は `~/state` に出る（`ros2 topic echo` で見ておくと、次に機体が
  前進するのか旋回するのかが事前に分かる）
"""
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from marker_approach.turn_drive_turn import Params, TurnDriveTurn

def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    x, y, z, w = x / n, y / n, z / n, w / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


class ApproachNode(Node):

    # ROSパラメータ名 -> (既定値, 制御則のパラメータ名)。角度は度で受けて rad に直す
    # 制御則のパラメータ。**既定値は Params から取る（ここには書かない）。**
    # 以前はここに数値を並べていたが、`turn_drive_turn.Params` と二重管理になり、
    # **実際に食い違っていた**（2026-09-23: Params を実機実測値へ更新しても、
    # ノード側の古い既定値が declare で上書きしていた）。
    # (ROSパラメータ名, Params の属性名)。末尾が _deg のものは度で受けて rad に直す。
    CONTROL_PARAMS = [
        ('standoff', 'standoff'),
        # ビードの置き場所（撮影位置に立ったときの機体から見た位置）。治具ごとに変わる
        ('bead_forward', 'bead_forward'),
        ('bead_right', 'bead_right'),
        ('pos_tolerance', 'pos_tolerance'),
        ('ang_tolerance_deg', 'ang_tolerance'),
        ('k_x', 'k_x'),
        ('k_yaw', 'k_yaw'),
        ('max_vx', 'max_vx'),
        ('max_wz', 'max_wz'),
        ('min_translation_speed', 'min_translation_speed'),
        ('min_wz', 'min_wz'),
        ('turn_tolerance_deg', 'turn_tolerance'),
        ('redirect_tolerance_deg', 'redirect_tolerance'),
        ('stop_lead_distance', 'stop_lead_distance'),
        ('turn_lead_angle_deg', 'turn_lead_angle'),
        ('fov_budget_deg', 'fov_budget'),
        ('drive_bearing_limit_deg', 'drive_bearing_limit'),
        ('settle_time', 'settle_time'),
        ('max_cycles', 'max_cycles'),
        ('min_progress', 'min_progress'),
        ('min_ambiguity', 'min_ambiguity'),
        ('normal_alpha', 'normal_alpha'),
        # 静止の判定（マーカーの見え方で。2026-09-28。時間決め打ちの alpha_settle_delay は廃止）
        ('still_window', 'still_window'),
        ('still_tolerance', 'still_tolerance'),
        ('still_max_extra', 'still_max_extra'),
        ('final_lost_timeout', 'final_lost_timeout'),
        # False にすると「マーカーの手前（視線上の standoff 点）」を狙う。
        # 届かない配置がなくなる代わりに、法線からのずれが残ったまま止まる
        ('use_normal', 'use_normal'),
    ]

    def __init__(self):
        super().__init__('marker_approach_node')

        defaults = Params()
        for name, ctl_name in self.CONTROL_PARAMS:
            v = getattr(defaults, ctl_name)
            self.declare_parameter(name, math.degrees(v) if name.endswith('_deg') else v)
        # base_link -> カメラ の取り付け（**実測して置き換えること**）
        # 2026-09-23 実機実測: 前脚の股関節軸→レンズ中心140mm、trunk原点は股関節軸の
        # 中点なので 193.4+140=333mm。高さは 床→レンズ160mm - 床→股関節軸125mm。
        # **0.0 のままだとマーカーを見失う**（tools/sim_approach.py で30本中21本）。
        self.declare_parameter('camera_x', 0.333)
        self.declare_parameter('camera_y', 0.0)
        self.declare_parameter('camera_z', 0.035)
        self.declare_parameter('camera_pitch_deg', 0.0)   # 下向きを正
        # 安全
        self.declare_parameter('min_distance', 0.35)      # これより近づいたら停止[m]
        self.declare_parameter('dry_run', True)
        self.declare_parameter('lost_timeout', 0.5)
        self.declare_parameter('max_runtime', 120.0)
        self.declare_parameter('rate', 20.0)
        # 並進中に観測がこの秒数より古くなったら、見失い判定(lost_timeout)を待たずに vx,wz を 0 にする。
        # 観測が戻れば続きを走る。0 で無効（マーカー用の既定。挙動は従来どおり）。
        # 2026-12-03 パネルの実走行: 歩行中に鋼板が画面下へ出て検出が消え、lost_timeout の0.5秒間
        # vx=0.35 を出し続けて狙いより27cm行き過ぎた。パネルの起動ファイルでは 0.25 を渡す
        # （検出は10Hzなので、1フレーム抜けただけでは止めない値）。
        self.declare_parameter('drive_stale_stop', 0.0)
        # 1周期=1行のCSV（空なら書かない）。**静止判定のしきい値を実機で決めるためのもの。**
        # 静止待ち中のマーカー位置の振れと、その間に観測した法線(alpha)のずれを突き合わせる
        self.declare_parameter('trace_csv', '')

        g = lambda n: self.get_parameter(n).value
        self.cam_xyz = (g('camera_x'), g('camera_y'), g('camera_z'))
        self.cam_pitch = math.radians(g('camera_pitch_deg'))
        self.min_distance = g('min_distance')
        self.dry_run = g('dry_run')
        self.lost_timeout = g('lost_timeout')
        self.max_runtime = g('max_runtime')
        rate = g('rate')
        self.drive_stale_stop = g('drive_stale_stop')
        self._stale_hold = False
        self.trace = None
        if g('trace_csv'):
            self.trace = open(g('trace_csv'), 'w', buffering=1)
            self.trace.write('t,obs_t,state,next_state,mx,my,mz,gamma_deg,alpha_obs_deg,ambiguity,'
                             'stationary,alpha_deg,alpha_trusted,vx,wz\n')

        kw = {}
        for name, ctl_name in self.CONTROL_PARAMS:
            v = g(name)
            kw[ctl_name] = math.radians(v) if name.endswith('_deg') else v
        # 視野の判定はカメラ位置で行う（base_linkではない）ので取り付けを渡す
        kw['camera_x'], kw['camera_y'] = self.cam_xyz[0], self.cam_xyz[1]
        params = Params(**kw)
        bad = params.validate()
        if bad:
            for b in bad:
                self.get_logger().error(f'パラメータが不整合です: {b}')
            raise SystemExit('パラメータを直してから起動してください')
        self.ctl = TurnDriveTurn(params)

        self.enabled = False
        self.started_at = None
        self.last_pose = None
        self.last_pose_time = None
        self.last_ambiguity = 0.0
        self.last_state = None
        self._abort_logged = False
        self._log_counter = 0

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_raw', 10)
        self.state_pub = self.create_publisher(String, '~/state', 10)
        # ビード位置（base_link座標）。**アームを向けるのはこの点。**
        # マーカーを別置きスタンドにする設計では、撮影位置に立ったとき
        # ビードは機体の右 bead_right・前 bead_forward に来る。到達誤差が
        # そのまま入るので、下流は決め打ち角度ではなくこの点から関節角を出せる。
        self.bead_pub = self.create_publisher(PointStamped, '~/bead_point', 10)
        # 到達したときだけ True を1回出す。**打ち切り・失敗・見失いでは出さない。**
        # #66 の goal_pose_bridge.py が NavigateToPose の STATUS_SUCCEEDED でだけ出すのと
        # 同じ契約にしてあり、下流のアーム側ノードはトリガ源(Nav2 / マーカー接近)を
        # 区別せずに購読できる。相対名なので既定で /goal_reached に解決する。
        self.reached_pub = self.create_publisher(Bool, 'goal_reached', 10)
        self.create_subscription(PoseStamped, 'marker_pose', self.on_pose, 10)
        self.create_subscription(DiagnosticArray, 'marker_diagnostics', self.on_diag, 10)
        self.create_subscription(Bool, '~/enable', self.on_enable, 10)
        self.create_timer(1.0 / rate, self.tick)

        if self.cam_xyz == (0.0, 0.0, 0.0) and self.cam_pitch == 0.0:
            self.get_logger().warn(
                'base_link -> カメラ の取り付けが未設定です（すべて0）。'
                'カメラ座標系のまま制御するため、実機では正しくありません。実測値を渡してください。')
        self.get_logger().info(
            f'接近制御(turn-drive-turn) 準備完了 standoff={params.standoff}m  '
            f'{"ゴール=法線上（正対して止まる）" if params.use_normal else "ゴール=視線上（マーカーの手前。法線ずれは残る）"}  '
            f'{"[dry_run] cmd_vel_raw は出しません" if self.dry_run else "[実走行] cmd_vel_raw を出します"}  '
            f'enable=False（~/enable に true を送るまで動きません）')

    def _now(self):
        """時刻[s]。**ROS時計を使う**（`use_sim_time:=true` なら sim の時計）。

        `time.time()`（実時間）で測っていたときは、Gazeboが実時間の0.7倍で
        動いているぶん**区間の静止待ちがsim内では0.5秒しか無く**、旋回の惰性が
        終わる前に測り直していた。90度旋回の着地が真値で約9度ずれた原因がこれ。
        実機では use_sim_time=false なので実時間と一致し、挙動は変わらない。
        """
        return self.get_clock().now().nanoseconds / 1e9

    # ---- 入力 ----

    def on_enable(self, msg):
        if msg.data and not self.enabled:
            self.enabled = True
            self.started_at = self._now()
            self.ctl.start(self.started_at)
            self._abort_logged = False
            self.get_logger().info('有効化されました。接近を開始します。')
        elif not msg.data and self.enabled:
            self.disable('外部からの停止指示')

    def on_diag(self, msg):
        for st in msg.status:
            if st.name != 'marker_detector':
                continue
            for kv in st.values:
                if kv.key == 'ambiguity':
                    try:
                        self.last_ambiguity = float(kv.value)
                    except ValueError:
                        self.last_ambiguity = 0.0

    def on_pose(self, msg):
        self.last_pose = msg
        self.last_pose_time = self._now()

    # ---- 幾何 ----

    def marker_in_base(self):
        """マーカー位置と法線の方位を base_link 座標系で返す。"""
        p = self.last_pose.pose
        R = quat_to_matrix(p.orientation)
        # マーカー面の法線 = マーカー座標系のz軸（カメラ座標系での表現）
        n = [R[0][2], R[1][2], R[2][2]]
        m = [p.position.x, p.position.y, p.position.z]

        # カメラの取り付け（ピッチのみ考慮。ロール・ヨーはゼロ前提）
        c, s = math.cos(self.cam_pitch), math.sin(self.cam_pitch)
        # 下向きピッチ: カメラ座標のxを前・zを上として、y軸まわりに -pitch 回す
        def rot(v):
            return [c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]]
        m = rot(m); n = rot(n)
        m = [m[0] + self.cam_xyz[0], m[1] + self.cam_xyz[1], m[2] + self.cam_xyz[2]]

        # 法線はロボット側を向くように符号を揃える
        if n[0] * m[0] + n[1] * m[1] + n[2] * m[2] > 0:
            n = [-n[0], -n[1], -n[2]]
        return m, math.atan2(n[1], n[0])

    # ---- 制御 ----

    def disable(self, reason, error=False):
        self.enabled = False
        self.publish(0.0, 0.0)
        (self.get_logger().error if error else self.get_logger().warn)(f'停止しました: {reason}')

    def _alpha_note(self, cmd):
        """ログの alpha に付ける注記。**視線接近では alpha は観測しているが使っていない**
        （＝そのまま残る姿勢誤差）ので、未観測と区別が付くようにする。"""
        if not cmd.alpha_trusted:
            return '(未確定・視線で代用)'
        if not self.ctl.p.use_normal:
            return '(視線接近のため未使用＝このずれが残る)'
        return ''

    def publish(self, vx, wz):
        t = Twist()
        t.linear.x, t.angular.z = vx, wz      # vy は出さない（前進を殺すため）
        if not self.dry_run:
            self.cmd_pub.publish(t)
        return t

    def tick(self):
        if not self.enabled:
            return

        now = self._now()
        if self.started_at is not None and now - self.started_at > self.max_runtime:
            self.disable(f'最大実行時間 {self.max_runtime}s を超過', error=True)
            return
        # 静止待ちと正対旋回だけは final_lost_timeout まで粘る（最後に見えた方位へ回して
        # 見つけ直す）。その間は古い観測で制御則を回すので、法線(gamma)は渡さない。
        stale = self.last_pose_time is None or now - self.last_pose_time > self.lost_timeout
        if stale:
            if self.last_pose_time is None or not self.ctl.marker_loss_tolerable():
                self.disable(f'マーカーを {self.lost_timeout}s 見失った', error=True)
                return
            if now - self.last_pose_time > self.ctl.p.final_lost_timeout:
                self.disable(f'マーカーを {self.ctl.p.final_lost_timeout}s 見失った'
                             '（正対旋回で見つけ直せなかった）', error=True)
                return

        m, gamma = self.marker_in_base()
        if stale:
            gamma = None
        dist = math.hypot(m[0], m[1])
        if dist < self.min_distance:
            self.disable(f'最小距離 {self.min_distance}m まで接近（実測 {dist:.3f}m）', error=True)
            return

        cmd = self.ctl.step(now, m[0], m[1], gamma, self.last_ambiguity,
                            obs_time=self.last_pose_time)
        if self.trace is not None:
            # 観測単体の alpha（平均する前）。静止判定の良し悪しはこれのばらつきで見る
            a_obs = ('' if gamma is None else
                     f'{math.degrees(math.remainder(gamma - math.atan2(m[1], m[0]) - math.pi, 2 * math.pi)):.2f}')
            self.trace.write(
                f'{now:.3f},{self.last_pose_time:.3f},{cmd.state},{self.ctl.next_state or ""},'
                f'{m[0]:.4f},{m[1]:.4f},{m[2]:.4f},'
                f'{"" if gamma is None else f"{math.degrees(gamma):.2f}"},{a_obs},'
                f'{self.last_ambiguity:.2f},{int(self.ctl.stationary)},'
                f'{math.degrees(cmd.alpha):.2f},{int(cmd.alpha_trusted)},{cmd.vx:.3f},{cmd.wz:.3f}\n')
        # 古い観測のまま直進やゴールへの旋回に移ったら、指令を出す前に止める
        if stale and not cmd.done and not self.ctl.marker_loss_tolerable():
            self.disable(f'マーカーを見失ったまま {cmd.state} に移ろうとした', error=True)
            return
        vx_out, wz_out = cmd.vx, cmd.wz
        hold = (self.drive_stale_stop > 0.0 and cmd.vx != 0.0
                and self.last_pose_time is not None
                and now - self.last_pose_time > self.drive_stale_stop)
        if hold:
            vx_out, wz_out = 0.0, 0.0
        if hold != self._stale_hold:
            self._stale_hold = hold
            if hold:
                self.get_logger().warn(
                    f'観測が {now - self.last_pose_time:.2f}s 途切れた。並進を止めて待つ')
            else:
                self.get_logger().info('観測が戻った。並進を再開する')
        self.publish(vx_out, wz_out)

        if cmd.bead is not None:
            pt = PointStamped()
            pt.header.stamp = self.get_clock().now().to_msg()
            pt.header.frame_id = 'base_link'
            pt.point.x, pt.point.y = float(cmd.bead[0]), float(cmd.bead[1])
            self.bead_pub.publish(pt)

        if cmd.state != self.last_state:
            self.last_state = cmd.state
            self.state_pub.publish(String(data=cmd.state))
            self.get_logger().info(f'== {cmd.state} == ({cmd.cycles + 1}周目)')

        # 打ち切りが決まった時点で理由を出す。**決定と停止の間に「正対へ旋回」が挟まる**ので、
        # 停止時にしか出さないと、画面上は理由なく正対を始めたように見える。
        if self.ctl.abort_reason is not None and not self._abort_logged:
            self._abort_logged = True
            self.get_logger().warn(
                f'打ち切りを決めました: {self.ctl.abort_reason}。'
                'マーカーへ向き直してから停止します')

        if cmd.done:
            if cmd.success:
                self.reached_pub.publish(Bool(data=True))
            self.disable(cmd.reason, error=not cmd.success)
            return

        self._log_counter += 1
        if self._log_counter % 10 == 1:
            self.get_logger().info(
                f'{cmd.state} | マーカー({m[0]:.3f},{m[1]:.3f}) 距離{cmd.dist:.3f}m '
                f'方位{math.degrees(cmd.bearing):+.1f}度'
                f'(カメラから{math.degrees(cmd.bearing_cam):+.1f}度) | '
                f'法線ずれalpha={math.degrees(cmd.alpha):+.1f}度'
                f'{self._alpha_note(cmd)} '
                f'曖昧性{self.last_ambiguity:.2f}{" 静止" if self.ctl.stationary else ""} | '
                f'ゴール誤差{cmd.pos_err * 1000:.0f}mm 方位{math.degrees(cmd.goal_bearing):+.1f}度 | '
                f'指令 vx={cmd.vx:+.3f} wz={cmd.wz:+.3f}'
                f'{" [dry_run]" if self.dry_run else ""}')


def main():
    rclpy.init()
    node = ApproachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
