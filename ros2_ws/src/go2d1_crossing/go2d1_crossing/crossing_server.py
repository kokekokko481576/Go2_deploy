"""防撓材を跨ぐ1回分を、ROS 2 のアクション CrossStiffener として呼べるようにするノード(#93)。

**実機では未確認**(Gazebo とダミーだけで確認)。中の流れは 12/8 の実機で通った planner の台本
(sim/go2d1/realrobot/go2d1_course)と同じだが、アクションの形では実機で動かしていない。

板の手前で純正が止まって立っているところから呼ぶ。中でやること(台本の ①a〜⑤):
  1. LiDAR のノードの確認済み(/go2d1/cross_ready の confirmed=1)を待つ
  2. 向きがずれていたら、純正でその場で回してそろえる(/cmd_vel_raw)
  3. ブリッジに送るのを止める(cmd_vel_to_sport_node の ~/set_enabled false、#92)
  4. 跨ぎ始めてよいかの合図(ready=1)を待つ
  5. /go2d1/mode で go2d1_ctrl に受け渡す(takeover)→ 合図を確かめ直す → cross → /go2d1/status で越え終わりを待つ
  6. 純正に返す(handback)→ ブリッジを再開する
入れていないもの:純正で近づく段(呼ぶ側、Nav2 など)、越えたあと AMCL に位置を返す段、
go2d1_ctrl と LiDAR のノード本体(planner にある。起動は今までどおり人が行う)。

dummy:=true のときは、go2d1_ctrl と LiDAR のノードなしで「止まる → ブリッジを止める → 待つ → 再開」だけをする
(BT の遷移を試す用。機体は動かない)。
"""
import math
import signal
import threading
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool

from go2d1_crossing.logic import (FRONT_X, advance, after_takeover_ok, fnum, from_cross, next_gain,
                                  parse_kv, ready_ok, steady, to_cross, wrap, yaw_of)
from go2d1_crossing_interfaces.action import CrossStiffener


class Stop(Exception):
    """段の途中でやめる(理由を result に入れる)"""

    def __init__(self, stage, reason):
        super().__init__(reason)
        self.stage, self.reason = stage, reason


class Canceled(Exception):
    pass


class BridgeOnFailed(Exception):
    """返したあと、ブリッジを再開できなかった(越え終わった位置は正しいので result に入れる)"""

    def __init__(self, reason, end):
        super().__init__(reason)
        self.reason, self.end = reason, end


class CrossingServer(Node):

    def __init__(self):
        super().__init__('go2d1_crossing_server')
        P = self.declare_parameter
        P('dummy', False)                   # true: go2d1_ctrl と LiDAR のノードなしで遷移だけ
        P('dummy_wait_s', 5.0)              # ダミーで「跨いでいるつもり」で待つ秒数
        P('bridge_service', '/cmd_vel_to_sport_node/set_enabled')
        P('bridge_timeout_s', 3.0)          # ブリッジの口が答えるまで待つ秒数(Gazebo の代わりの口は起き上がるのに 10 秒ほど)
        P('bridge_required', True)          # ブリッジの口がないとき止める(Gazebo で口がない構成なら false)
        # ブリッジを止めている間、「まだ止めておく」を送る(#92 の ~/keep_disabled)。このサーバーが落ちると途絶え、
        # ブリッジは純正が機体を持っているときだけ自動で再開する。間隔は目安で、実機で決める
        P('bridge_keep_topic', '/cmd_vel_to_sport_node/keep_disabled')
        P('bridge_keep_period_s', 0.5)
        # Gazebo 用:純正の代わり(歩く係)は、go2d1_ctrl が支え始めてから止めないと崩れる(12/4)。
        # true なら「ブリッジを止める」を受け渡しの直後に回す。実機は false(受け渡す前に止める。12/8 実機と同じ順)
        P('bridge_off_after_takeover', False)
        P('odom_scale', 1.15)               # 純正の odom の倍率(実機 1.15、Gazebo 1.0)
        P('rot_speed', 0.6)                 # その場で回す速さ [rad/s]。純正は遅いと足が出ない(旋回の下限 0.60、#75)
        P('tol_deg', 3.0)                   # この向きまでなら回さない [°]
        P('over_deg', 2.5)                  # 0° を越えて反対側へ狙う量 [°](tol_deg より小さく)
        P('lead_deg', 0.0)                  # odom で残りこの角度になったら止める [°]
        P('spread_max_deg', 3.0)            # 回したあとの向きのばらつきの上限 [°]
        P('align_tries', 5)
        P('align_timeout_s', 20.0)
        P('confirmed_timeout_s', 20.0)
        P('ready_timeout_s', 20.0)
        P('takeover_wait_s', 10.0)          # 受け取ったあと待つ(よろけが収まるのを待つ。12/2 の手順と同じ)
        P('after_takeover_timeout_s', 15.0)  # 受け取ったあとの合図を待つ(確認済みが一度消えて 2〜7 秒で戻ることがある。12/8 実機)
        P('yaw_after_deg', 10.0)            # 受け取ったあとは向きをここまで許す(受け取るときに 4〜5° 回る)
        P('cross_timeout_s', 60.0)          # 跨ぎが終わらなければ止める(何も送らない。人が止める)
        P('handback_timeout_s', 30.0)
        P('temp_start', 48.0)               # これより熱ければ始めない [℃]
        P('temp_stop', 55.0)                # 回している間にこれを超えたらやめる [℃]
        P('temp_required', False)           # 温度(/lowstate)が読めないとき止める(Gazebo では読めない)
        self.p = lambda k: self.get_parameter(k).value

        self._lock = threading.Lock()
        self._busy = False
        self._stopping = False   # Ctrl+C・SIGTERM で立てる。動いている goal は次の待ちで止まる
        self._goal_lock = threading.Lock()   # goal を 1 つだけ(_on_goal で取り、_execute の finally で外す)
        self.bridge_off = False
        self.st = {'ready': None, 'ready_t': -1e9, 'odom': None, 'odom_t': -1e9, 'amcl': None, 'amcl_odom': None,
                   'status': None, 'status_t': -1e9, 'sp_t': -1e9, 'temp': None, 'temp_t': -1e9}
        self.ready_log = []
        self.pose0 = None   # (地図の位置, そのときの odom)。AMCL を使わないときの「今の位置」の元
        self.origin = None
        self.feed_on = False

        sub = MutuallyExclusiveCallbackGroup()
        self.create_subscription(String, '/go2d1/cross_ready', self._on_ready, 10, callback_group=sub)
        self.create_subscription(String, '/go2d1/status', self._on_status, 10, callback_group=sub)
        self.create_subscription(PoseWithCovarianceStamped, '/go2d1/start_pose', self._on_sp, 10, callback_group=sub)
        self.create_subscription(Odometry, '/go2_state_bridge/odom', self._on_odom, 50, callback_group=sub)
        self.create_subscription(PoseWithCovarianceStamped, '/go2_localization/amcl_pose', self._on_amcl, 10,
                                 callback_group=sub)
        try:  # 関節の温度(Go2_deploy の monitor_temp.py と同じ読み方)。型がなければ読まない
            from rclpy.qos import qos_profile_sensor_data
            from unitree_go.msg import LowState
            self.create_subscription(LowState, '/lowstate', self._on_low, qos_profile_sensor_data, callback_group=sub)
        except ImportError:
            self.get_logger().warn('unitree_go がない:関節の温度を見ない')
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.raw_pub = self.create_publisher(PoseWithCovarianceStamped, '/go2d1/start_pose_raw', 10)
        self.mode_pub = self.create_publisher(String, '/go2d1/mode', 10)
        self.bridge = self.create_client(SetBool, self.p('bridge_service'), callback_group=ReentrantCallbackGroup())
        self.keep_pub = self.create_publisher(Empty, self.p('bridge_keep_topic'), 10)
        self.create_timer(self.p('bridge_keep_period_s'), self._keep_bridge_off,
                          callback_group=MutuallyExclusiveCallbackGroup())
        # LiDAR のノードの手がかり(今の位置を cross で)を 2 回/秒送る。受け渡す前の段の間だけ
        self.create_timer(0.5, self._feed_raw, callback_group=sub)

        self._server = ActionServer(self, CrossStiffener, 'cross_stiffener', execute_callback=self._execute,
                                    goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                    callback_group=ReentrantCallbackGroup())
        if self.p('dummy'):
            self.get_logger().warn('cross_stiffener を受ける(ダミー:go2d1_ctrl と LiDAR のノードは使わない。機体は跨がない)')
        else:
            self.get_logger().warn(
                'cross_stiffener を受ける。**実機では未確認**(Gazebo とダミーだけで確認)。実機で使う前に、'
                'ブリッジを止める・受け渡す・戻す を1段ずつ確かめること(非常停止とリモコンを手元に)')

    # ---------------- 受けるもの ----------------
    def _on_ready(self, m):
        r = parse_kv(m.data)
        now = time.monotonic()
        with self._lock:
            self.st['ready'], self.st['ready_t'] = r, now
            self.ready_log.append((now, r))
            del self.ready_log[:-200]

    def _on_status(self, m):
        with self._lock:
            self.st['status'], self.st['status_t'] = parse_kv(m.data), time.monotonic()

    def _on_sp(self, _):
        self.st['sp_t'] = time.monotonic()

    def _on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        v, w = m.twist.twist.linear, m.twist.twist.angular.z
        with self._lock:
            self.st['odom'] = (p.x, p.y, yaw_of(q), math.hypot(v.x, v.y), w)
            self.st['odom_t'] = time.monotonic()

    def _on_amcl(self, m):
        p = m.pose.pose
        with self._lock:
            self.st['amcl'] = (p.position.x, p.position.y, yaw_of(p.orientation))
            self.st['amcl_odom'] = self.st['odom']

    def _on_low(self, m):
        t = max(int(m.motor_state[i].temperature) for i in range(12))
        with self._lock:
            self.st['temp'], self.st['temp_t'] = t, time.monotonic()

    # ---------------- 小物 ----------------
    def ready(self, max_age=0.5):
        with self._lock:
            r, t = self.st['ready'], self.st['ready_t']
        return r if time.monotonic() - t <= max_age else None

    def status(self, max_age=1.0):
        with self._lock:
            s, t = self.st['status'], self.st['status_t']
        return s if time.monotonic() - t <= max_age else None

    def temp(self):
        with self._lock:
            t, tt = self.st['temp'], self.st['temp_t']
        return t if time.monotonic() - tt <= 2.0 else None

    def odom_fresh(self, max_age=0.5):
        """純正の odom(値, 届いた時刻)。max_age より古ければ値は None"""
        with self._lock:
            o, t = self.st['odom'], self.st['odom_t']
        return (o if time.monotonic() - t <= max_age else None), t

    def odom_xyyaw(self):
        with self._lock:
            o = self.st['odom']
        return None if o is None else (o[0], o[1], o[2])

    def pose_now(self):
        """今の位置(map)。AMCL を使うなら AMCL を受けてからの odom で進めたもの、使わないなら pose0 + odom"""
        with self._lock:
            o_, a, ao = self.st['odom'], self.st['amcl'], self.st['amcl_odom']
        o1 = None if o_ is None else (o_[0], o_[1], o_[2])
        if self.use_amcl:
            if a is None:
                return None
            return a if (ao is None or o1 is None) else advance(a, ao[:3], o1, self.p('odom_scale'))
        if self.pose0 is None:
            return None
        p0, o0 = self.pose0
        return p0 if (o0 is None or o1 is None) else advance(p0, o0, o1, self.p('odom_scale'))

    def reseed(self, p):
        """AMCL を使わないとき、今の位置をこの位置に置き直す(以後は odom で進める)"""
        if p is not None and not self.use_amcl:
            self.pose0 = (p, self.odom_xyyaw())

    def lidar_pose(self):
        """確認済みなら cross_ready(dist・y・yaw_deg)から地図の位置。cross の x = 0.75 − dist"""
        r = self.ready()
        if not (self.origin and r and r.get('confirmed') == '1'):
            return None
        d, y, yd = fnum(r, 'dist'), fnum(r, 'y'), fnum(r, 'yaw_deg')
        if None in (d, y, yd) or any(map(math.isnan, (d, y, yd))):
            return None
        return from_cross(self.origin, FRONT_X - d, y, math.radians(yd))

    def _feed_raw(self):
        if not self.feed_on or self.origin is None:
            return
        p = self.pose_now()
        if p is None:
            return
        cx, cy, cyaw = to_cross(self.origin, *p)
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'cross'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = cx, cy
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(cyaw / 2), math.cos(cyaw / 2)
        self.raw_pub.publish(m)

    def send_vel(self, vx, wz=0.0):
        t = Twist()
        t.linear.x, t.angular.z = vx, wz
        self.vel_pub.publish(t)

    def send_mode(self, word):
        """go2d1_ctrl は変わったときだけ効くので、1.5 秒・10 回/秒送る(台本と同じ)"""
        for _ in range(15):
            self.mode_pub.publish(String(data=word))
            time.sleep(0.1)

    def sleep(self, dt):
        """待つ。取り消しを見る"""
        end = time.monotonic() + dt
        while time.monotonic() < end:
            if self.gh.is_cancel_requested:
                raise Canceled()
            if self._stopping or not rclpy.ok():
                raise Stop(self.stage, 'ノードが終わる(Ctrl+C)')
            time.sleep(0.02)

    def fb(self, stage, detail=''):
        self.stage = stage
        f = CrossStiffener.Feedback()
        f.stage, f.detail = stage, detail
        self.gh.publish_feedback(f)
        self.get_logger().info(f'[{stage}] {detail}')

    def _keep_bridge_off(self):
        """goal の間、ブリッジを止めているなら「まだ止めておく」を送る(#92)"""
        if self._busy and self.bridge_off:
            self.keep_pub.publish(Empty())

    def set_bridge(self, on):
        """ブリッジに送る/送らない(#92 の ~/set_enabled)。口がなく bridge_required が false なら飛ばす"""
        if not self.bridge.wait_for_service(timeout_sec=2.0):
            if self.p('bridge_required'):
                raise Stop(self.stage, f'ブリッジの口 {self.p("bridge_service")} がない')
            self.get_logger().warn(f'ブリッジの口 {self.p("bridge_service")} がない(bridge_required:=false なので飛ばす)')
            return
        if not on:
            # 呼ぶ前に立てる:答えが来なくても(タイムアウト)、実際には止まっていることがある。
            # 立てておけば、やめるときに必ず再開を試し、止めている間は「まだ止めておく」を送る
            self.bridge_off = True
        fut = self.bridge.call_async(SetBool.Request(data=on))
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > self.p('bridge_timeout_s'):
                raise Stop(self.stage, 'ブリッジの口が答えない')
            time.sleep(0.02)
        res = fut.result()
        if not res.success:
            raise Stop(self.stage, f'ブリッジの口が断った:{res.message}')
        self.bridge_off = not on

    def stop_and_settle(self):
        """0 を 0.5 秒送る → odom の速さ・向きの速さが小さいまま 1 秒続くまで待つ(最大 5 秒)"""
        for _ in range(10):
            self.send_vel(0.0)
            time.sleep(0.05)
        t0, still = time.monotonic(), None
        while time.monotonic() - t0 < 5.0:
            time.sleep(0.05)
            o, _ = self.odom_fresh(0.5)
            if o is not None and o[3] < 0.05 and abs(o[4]) < 0.05:
                still = still or time.monotonic()
                if time.monotonic() - still >= 1.0:
                    return True
            else:
                still = None
        return False

    # ---------------- アクション ----------------
    def _on_goal(self, _):
        # 受けるか決めるのと「使用中」にするのを 1 つで(_busy を見てから立てるまでのすき間をなくす)
        if not self._goal_lock.acquire(blocking=False):
            self.get_logger().warn('跨いでいる途中なので、新しい goal は受けない')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        self._busy = True
        self.gh, self.stage, self.bridge_off = gh, 'check', False
        self.handed_over = self.handed_back = False
        g = gh.request
        self.origin = (g.origin_x, g.origin_y, g.origin_yaw)
        self.use_amcl = g.use_amcl
        self.pose0 = None if g.use_amcl else ((g.initial_x, g.initial_y, g.initial_yaw), None)
        res = CrossStiffener.Result()
        res.x = res.y = res.yaw = float('nan')
        try:
            if self.p('dummy'):
                self._run_dummy()
            else:
                end = self._run()
                if end is not None:
                    res.x, res.y, res.yaw = end
            res.success, res.stage = True, 'done'
            gh.succeed()
        except Canceled:
            res.stage = self.stage
            if self.handed_over:
                # 受け渡したあとは go2d1_ctrl に任せる(途中で引きはがさない)。ここからは何も送らない
                res.reason = '取り消された(受け渡したあと:機体は go2d1_ctrl が持っている。人が見て handback か down を送る)'
            else:
                res.reason = '取り消された(受け渡す前:止めた)'
                self._restore()
            self.get_logger().warn(res.reason)
            gh.canceled()
        except Stop as e:
            res.stage, res.reason = e.stage, e.reason
            if not self.handed_over:
                self._restore()
            else:
                res.reason += '(受け渡したあと:機体は go2d1_ctrl が持っている。人が見て handback か down を送る)'
            self.get_logger().error(f'[{e.stage}] 止めた:{res.reason}')
            gh.abort()
        except BridgeOnFailed as e:
            # 返したあと:越え終わった位置は正しいので入れて返す(BT が使える)
            res.stage, res.reason = 'bridge_on', f'ブリッジを再開できない:{e.reason}。set_enabled(true) を人が呼ぶ'
            res.x, res.y, res.yaw = e.end if e.end is not None else (res.x, res.y, res.yaw)
            self.get_logger().error(res.reason)
            gh.abort()
        except Exception as e:   # 思わぬ失敗:分け方は Stop・Canceled と同じ
            res.stage, res.reason = self.stage, f'思わぬ失敗:{type(e).__name__}: {e}'
            if not self.handed_over:
                self._restore()
            else:
                res.reason += '(受け渡したあと:機体は go2d1_ctrl が持っている。人が見て handback か down を送る)'
            self.get_logger().error(f'[{self.stage}] {res.reason}')
            gh.abort()
        finally:
            self.feed_on = False
            res.handed_over, res.handed_back = self.handed_over, self.handed_back
            self._busy = False
            self._goal_lock.release()
        return res

    def _restore(self):
        """受け渡す前にやめたとき:純正に 0 速度を送り、ブリッジを止めていたら再開する"""
        self.feed_on = False
        for _ in range(10):
            self.send_vel(0.0)
            time.sleep(0.05)
        if self.bridge_off:
            try:
                self.set_bridge(True)
            except Exception as e:   # Stop 以外(RCLError など)でも、goal を必ず終わらせる
                why = e.reason if isinstance(e, Stop) else f'{type(e).__name__}: {e}'
                self.get_logger().error(f'ブリッジを再開できない:{why}。estop.sh・リモコンで')

    def _run_dummy(self):
        self.fb('dummy', '止まる(0 速度を 0.5 秒)')
        for _ in range(10):
            self.send_vel(0.0)
            self.sleep(0.05)
        self.stage = 'bridge_off'
        self.fb('bridge_off', 'ブリッジに送るのを止める')
        self.set_bridge(False)
        self.fb('cross', f'跨いでいるつもりで {self.p("dummy_wait_s"):.0f} 秒待つ')
        self.sleep(self.p('dummy_wait_s'))
        self.fb('bridge_on', 'ブリッジを再開する')
        self.set_bridge(True)

    def _run(self):
        P = self.p
        # ---- 0. 前提 ----
        self.fb('check', 'go2d1_ctrl(/go2d1/status)・LiDAR のノード(/go2d1/cross_ready)・純正の odom を見る')
        self.sleep(1.5)
        s = self.status()
        if s is None:
            raise Stop('check', 'go2d1_ctrl の /go2d1/status が来ない(受け取り待ちで起動していない?)')
        if s.get('policy') == 'running':
            raise Stop('check', 'go2d1_ctrl がもう方策で動いている')
        if self.ready(1.0) is None:
            raise Stop('check', 'LiDAR のノードの /go2d1/cross_ready が来ない')
        if self.odom_fresh(1.0)[0] is None:
            raise Stop('check', '純正の odom(/go2_state_bridge/odom)が来ない')
        t = self.temp()
        if t is None and P('temp_required'):
            raise Stop('check', '関節の温度(/lowstate)が読めない')
        if t is not None and t > P('temp_start'):
            raise Stop('check', f'関節が熱い({t}℃ > {P("temp_start"):.0f}℃)。伏せて冷ましてから')
        if self.use_amcl and self.st['amcl'] is None:
            raise Stop('check', 'AMCL の位置(/go2_localization/amcl_pose)が来ない')
        if not self.use_amcl:
            self.pose0 = (self.pose0[0], self.odom_xyyaw())
        self.feed_on = True

        # ---- 1. 確認済みを待つ ----
        self.fb('wait_confirmed', f'立ったまま LiDAR の確認済みを待つ({P("confirmed_timeout_s"):.0f} 秒まで)')
        t0, since = time.monotonic(), None
        while True:
            self.sleep(0.05)
            r = self.ready()
            if r is not None and r.get('confirmed') == '1':
                since = since or time.monotonic()
                if time.monotonic() - since >= 1.0:
                    break   # r は確認済みの値(ここで読み直すと、時刻の境目で None になることがある)
            else:
                since = None
            if time.monotonic() - t0 > P('confirmed_timeout_s'):
                why = r.get('why', '') if r else 'cross_ready が来ない'
                raise Stop('wait_confirmed', f'確認済みにならない(理由 {why})。板の周り(壁・板の奥の物)を見る')
        self.fb('wait_confirmed', f'確認済み:dist {r.get("dist")} 向き {r.get("yaw_deg")}° 左右 {r.get("y")}')
        self.reseed(self.lidar_pose())

        # ---- 2. 向きをそろえる ----
        self.stage = 'align'
        self._align()
        self.reseed(self.lidar_pose())

        # ---- 3. ブリッジを止める(実機:もう純正で歩かないので、ここで) ----
        if not P('bridge_off_after_takeover'):
            self.fb('bridge_off', 'ブリッジに送るのを止める(Move(0,0,0) と StopMove を 1 回ずつ)')
            self.set_bridge(False)

        # ---- 4. 合図を待つ ----
        self.fb('wait_ready', f'跨ぎ始めてよいかの合図を待つ({P("ready_timeout_s"):.0f} 秒まで)')
        self._wait(lambda r: ready_ok(r), P('ready_timeout_s'), 1.0, 'wait_ready')

        # ---- 5. 受け渡す ----
        self.stage = 'takeover'
        t = self.temp()
        if t is not None and t > P('temp_start'):
            raise Stop('takeover', f'関節が熱い({t}℃)')
        if self.status() is None:
            raise Stop('takeover', 'go2d1_ctrl の /go2d1/status が来ない(落ちた?)')
        self.fb('takeover', '/go2d1/mode に takeover を送る')
        self.handed_over = True   # 送る前に立てる(台本の TAKEN=1 と同じ)
        self.send_mode('takeover')
        if P('bridge_off_after_takeover'):   # Gazebo:go2d1_ctrl が支え始めてから、純正の代わりを止める
            self.stage = 'bridge_off'
            self.set_bridge(False)
        self.fb('wait_after_takeover', f'受け取ったあと {P("takeover_wait_s"):.0f} 秒待ってから、合図を確かめ直す')
        self.sleep(P('takeover_wait_s'))
        if self.status() is None:
            raise Stop('wait_after_takeover', 'go2d1_ctrl の /go2d1/status が止まった(落ちた?)')
        self._wait(lambda r: after_takeover_ok(r, P('yaw_after_deg')), P('after_takeover_timeout_s'), 1.0,
                   'wait_after_takeover')
        t0 = time.monotonic()
        while time.monotonic() - self.st['sp_t'] > 1.0:
            self.sleep(0.05)
            if time.monotonic() - t0 > 5.0:
                raise Stop('wait_after_takeover', '跨ぎ始めの位置(/go2d1/start_pose)が届かない')
        self.feed_on = False

        # ---- 6. 跨ぐ ----
        self.fb('cross', '/go2d1/mode に cross を送る')
        self.send_mode('cross')
        t0 = time.monotonic()
        while True:
            self.sleep(0.05)
            s = self.status()
            if s is not None and s.get('policy') == 'running':
                break
            if time.monotonic() - t0 > 10.0:
                raise Stop('cross', '方策が始まらない(start_pose が古いと断られる)')
        self.fb('cross', f'跨いでいる({P("cross_timeout_s"):.0f} 秒まで)')
        t0, bad = time.monotonic(), None
        end = None
        while True:
            self.sleep(0.05)
            s = self.status()
            if s is not None and s.get('done') == '1' and s.get('policy') == 'stopped':
                cx = fnum(s, 'x')
                if cx is not None:
                    end = from_cross(self.origin, cx, fnum(s, 'y', 0.0), math.radians(fnum(s, 'yaw_deg', 0.0)))
                self.fb('cross', f'越え終わった(cross の x {s.get("x")}・y {s.get("y")})')
                break
            if s is not None and s.get('policy') == 'stopped' and s.get('done') != '1':
                bad = bad or time.monotonic()
                if time.monotonic() - bad > 2.0:
                    raise Stop('cross', f'方策が止まったのに越え終わっていない(x {s.get("x")})')
            else:
                bad = None
            if time.monotonic() - t0 > P('cross_timeout_s'):
                raise Stop('cross', '越え終わらない。人が見て止める(LT + B など)。ここからは何も送らない')

        # ---- 7. 返す ----
        self.fb('handback', '/go2d1/mode に handback を送り、go2d1_ctrl が終わるのを待つ')
        self.send_mode('handback')
        t0 = time.monotonic()
        while True:   # status が 3 秒止まったら終わった
            with self._lock:
                st_t = self.st['status_t']
            if time.monotonic() - st_t >= 3.0:
                break
            self.sleep(0.1)
            if time.monotonic() - t0 > P('handback_timeout_s'):
                raise Stop('handback', 'go2d1_ctrl が終わらない(純正に戻っていない?go2_switch status で確かめる)')
        # 純正が機体を持ったか:純正の odom(sportmodestate から)が、go2d1_ctrl が終わったあとに届いて、新しいこと
        # (低レベルで動かしている間は sportmodestate が止まる。12/8 実機)。go2d1_ctrl が落ちただけなら来ない → 止める
        while True:
            o, ot = self.odom_fresh(0.5)
            if o is not None and ot > st_t:
                break
            self.sleep(0.1)
            if time.monotonic() - t0 > P('handback_timeout_s'):
                raise Stop('handback', 'go2d1_ctrl は終わったが、純正の odom が来ない(純正に戻っていない?go2_switch status で確かめる)')
        self.handed_over, self.handed_back = False, True
        # 返し方が crouch なら伏せている。ブリッジは伏せた純正にも 0 の Move を送るが、12/10 実機で伏せたまま
        # ブリッジを動かしても問題はなかった(立たせるのは人がリモコンで)
        self.fb('bridge_on', 'ブリッジを再開する(返し方が crouch なら伏せている。人がリモコンで立たせる)')
        self.stage = 'bridge_on'
        try:
            self.set_bridge(True)
        except Stop as e:
            raise BridgeOnFailed(e.reason, end)
        return end

    def _wait(self, ok, timeout, hold, stage):
        t0, since = time.monotonic(), None
        while True:
            self.sleep(0.05)
            r = self.ready()
            if ok(r):
                since = since or time.monotonic()
                if time.monotonic() - since >= hold:
                    self.fb(stage, f'合図あり:dist {r.get("dist")} 向き {r.get("yaw_deg")}° 左右 {r.get("y")}')
                    return
            else:
                since = None
            if time.monotonic() - t0 > timeout:
                why = r.get('why', '') if r else 'cross_ready が来ない'
                raise Stop(stage, f'合図が出ない(理由 {why})')

    def _align(self):
        """確認済みの向きが ±tol° を超えていたら、純正でその場で回して戻す(台本の align と同じ)。
        LiDAR の向きは遅れて届くので、回す量は odom の向き(IMU)で測る → 止まってから届いた確認済みの中央値で
        見直す(align_tries 回まで。回り足りなければ次は多めに)。
        狙う先は 0° でなく、0° を越えた反対側の範囲の中(over_deg)。+3.1° なら -2.5° まで約 5.6° 回す。
        純正は小さい指令ではほとんど回らない(12/8 実機:-3.8° に 0.7°)ので、多めに出してちょうど ±tol に入れる"""
        P = self.p
        if not 0.3 <= P('rot_speed') <= 1.0:
            raise Stop('align', f'rot_speed {P("rot_speed")} は 0.3〜1.0 rad/s で')
        t_start, tries, gain, still_n, turned = time.monotonic(), 0, 1.0, 0, False
        while True:
            yd = self._steady_yaw(time.monotonic())
            if abs(yd) <= P('tol_deg'):
                self.fb('align', f'向き {yd:+.1f}°' + ('(そろった)' if turned else f'(±{P("tol_deg"):.0f}° 以内。回さない)'))
                return
            if tries >= P('align_tries') or time.monotonic() - t_start > P('align_timeout_s'):
                raise Stop('align', f'{tries} 回回しても向きがそろわない(今 {yd:+.1f}°)。人がリモコンで向きを直す')
            tries, turned = tries + 1, True
            want = -math.radians(yd + math.copysign(P('over_deg'), yd))   # 0° を越えて反対側の範囲の中を狙う
            goal = want * gain
            w = math.copysign(P('rot_speed'), goal)
            o0, _ = self.odom_fresh(0.5)
            if o0 is None:
                raise Stop('align', '純正の odom が来ない。回さない')
            y0, t1, why = o0[2], time.monotonic(), None
            self.fb('align', f'向き {yd:+.1f}° → 純正でその場で {math.degrees(goal):+.1f}° 回す({P("rot_speed"):.2f} rad/s、{-math.copysign(P("over_deg"), yd):+.1f}° を狙う、{tries} 回目)')
            while True:
                self.send_vel(0.0, w)
                self.sleep(0.02)
                o1, _ = self.odom_fresh(0.5)
                if o1 is None:
                    why = '純正の odom が来ない(回った量が分からない)'
                    break
                done = wrap(o1[2] - y0)
                if abs(goal) - math.copysign(1, goal) * done <= math.radians(P('lead_deg')):
                    break
                if time.monotonic() - t1 > abs(goal) / P('rot_speed') * 3 + 2:
                    why = '時間内に回り切らない(純正が回っていない?)'
                    break
                t = self.temp()
                if t is not None and t > P('temp_stop'):
                    why = f'関節の温度 {t}℃ が {P("temp_stop"):.0f}℃ を超えた'
                    break
            self.stop_and_settle()
            done = wrap(self.odom_xyyaw()[2] - y0)
            self.fb('align', f'odom で {math.degrees(done):+.1f}° 回った')
            if abs(done) < math.radians(0.5):
                still_n += 1
                if still_n >= 2 and not why:
                    why = '2 回続けてほとんど回らない(純正が回っていない?)'
            else:
                still_n = 0   # 「2 回続けて」なので、回ったら数え直す
            gain = next_gain(gain, want, done)
            if why:
                raise Stop('align', why)

    def _steady_yaw(self, after):
        """after より後に届いた確認済みの向き(最後の 1.5 秒分)の中央値。5 秒たっても落ち着かなければ止める"""
        t1, why = time.monotonic(), '確認済みの向きが届かない(確認済みでなくなった?)'
        while time.monotonic() - t1 < 5.0:
            self.sleep(0.05)
            now = time.monotonic()
            with self._lock:
                v = [(t, fnum(r, 'yaw_deg')) for t, r in self.ready_log if t > after and r.get('confirmed') == '1']
            if not v or now - max(after, v[0][0]) < 1.5:
                continue
            yd, why2 = steady([y for t, y in v if t >= now - 1.5], self.p('spread_max_deg'))
            if yd is not None:
                return yd
            why = why2
        raise Stop('align', f'{why}(5 秒)。回さずに止めた')


def main(args=None):
    try:   # Ctrl+C を rclpy に取らせない(取られると、そのあと 0 速度を送れない)
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except ImportError:
        rclpy.init(args=args)
    # SIGINT は、バックグラウンドで起動されると無視(SIG_IGN)を受け継ぐので、Python の既定に戻す。
    # SIGTERM(docker stop など)も同じ道(KeyboardInterrupt)へ。ブリッジ(cmd_vel_to_sport_node.py)と同じ
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = CrossingServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        # spin() は C の側で待ち続けて Ctrl+C が届かないので、短い spin_once を回す(ブリッジと同じ)
        while rclpy.ok():
            ex.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        # 0 速度を送り終えるまで、2 回目の Ctrl+C で中断されないように
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node._stopping = True   # 動いている goal(回している途中など)は次の待ちで Stop になる
        if node._busy and not node.handed_over:
            # 受け渡す前:goal が回すのをやめるのを少し待ってから、純正に 0 を送る。ブリッジを止めていたら、
            # このサーバーが終わると「まだ止めておく」が途絶え、ブリッジは純正が機体を持っていれば 3 秒で自分で再開する(#92)
            time.sleep(0.2)
            for _ in range(10):
                node.send_vel(0.0)
                time.sleep(0.05)
            node.get_logger().warn('Ctrl+C:受け渡す前なので 0 速度を送った')
        elif node._busy:
            node.get_logger().warn('Ctrl+C:受け渡したあと。機体は go2d1_ctrl が持っている(人が handback か down を送る)')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        ex.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
