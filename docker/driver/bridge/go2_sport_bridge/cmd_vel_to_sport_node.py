import json
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Empty
from std_srvs.srv import SetBool
from unitree_api.msg import Request
from unitree_go.msg import SportModeState

# unitree_ros2/example/src/include/common/ros2_sport_client.h の定義に合わせる
ROBOT_SPORT_API_ID_MOVE = 1008
ROBOT_SPORT_API_ID_STOP_MOVE = 1003


def _clamp_abs(value, limit):
    return max(-limit, min(limit, value))


class CmdVelToSportNode(Node):

    def __init__(self):
        super().__init__('cmd_vel_to_sport_node')

        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('watchdog_timeout', 0.5)
        # 速度クランプ。cmd_vel_safety でもかかるが、ブリッジ単体で使う場合の保険。
        # **下限に注意**: 前進の実用下限は0.35m/s、旋回は0.60rad/s(2026-09-23実機実測、#75)。
        # 上限をそこまで下げてはいけない。cmd_vel_safety の上限(0.45/1.10)を切らない値にしてある。
        self.declare_parameter('max_vx', 0.5)
        self.declare_parameter('max_vy', 0.2)
        self.declare_parameter('max_wz', 1.2)
        # 止めている間の保険(#92、レビューで追加)。値は目安で、**実機で決める**。
        # 呼んだ側は止めている間 ~/keep_disabled(std_msgs/Empty)を送り続ける。
        # keep_disabled_timeout 秒途絶えたら、純正が機体を持っているとき
        # (sportmodestate が sport_state_fresh 秒以内に届いている)だけ送るのを再開する。
        # 0 以下にすると自動では戻さない(set_enabled(true) を待つだけ)。
        self.declare_parameter('keep_disabled_timeout', 3.0)
        self.declare_parameter('sport_state_fresh', 0.5)

        publish_rate = self.get_parameter('publish_rate').value
        self._timeout = self.get_parameter('watchdog_timeout').value
        self._max_vx = self.get_parameter('max_vx').value
        self._max_vy = self.get_parameter('max_vy').value
        self._max_wz = self.get_parameter('max_wz').value
        self._keep_timeout = self.get_parameter('keep_disabled_timeout').value
        self._sport_fresh = self.get_parameter('sport_state_fresh').value

        self._last_cmd = Twist()
        self._last_recv_time = None
        self._watchdog_triggered = False
        # 送るのを止めている間は False(~/set_enabled で切り替える。#92)
        self._enabled = True
        # 時刻は time.monotonic()(壁時計は NTP などで飛ぶことがあり、飛ぶと止めている間に再開してしまう)
        self._keep_time = None        # 最後に「まだ止めておく」を受けた時刻(set_enabled(false) も含む)
        self._sport_time = None       # 最後に sportmodestate を受けた時刻
        self._waiting_logged = False  # 「純正が持っていないので待つ」を1回だけ出す

        self._pub = self.create_publisher(Request, '/api/sport/request', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)
        self.create_timer(1.0 / publish_rate, self._on_timer)
        # 送るのを止める/再開する口(#92)。低レベル制御(跨ぎの方策など)に機体を渡す間は、
        # ブリッジが20HzでMove(0,0,0)を送り続けると指令がぶつかるので、プロセスを落とさずに止める。
        self.create_service(SetBool, '~/set_enabled', self._on_set_enabled)
        self.create_subscription(Empty, '~/keep_disabled', self._on_keep_disabled, 10)
        # 純正(スポーツモード)が機体を持っている間だけ届く。低レベル制御に渡すと止まる
        # (2026-12-08 実機:受け渡しの0.2秒後から、返すまで来なかった)
        self.create_subscription(SportModeState, 'sportmodestate', self._on_sport_state, 10)

        self.get_logger().info(
            'cmd_vel_to_sport ready: cmd_vel -> /api/sport/request '
            f'(Move, api_id={ROBOT_SPORT_API_ID_MOVE}) at {publish_rate}Hz, '
            f'watchdog={self._timeout}s, '
            f'上限 vx={self._max_vx} vy={self._max_vy} wz={self._max_wz}。'
            '事前にSport ClientでStandUp/BalanceStand'
            '(unitree_ros2_example go2_sport_client 4)を実行し、'
            '**機体を「通常モード」にしておくこと**(他モードではMoveを受けても歩かない)。'
            f' 止めている間の保険: ~/keep_disabled が{self._keep_timeout}s途絶え、'
            f'sportmodestate が{self._sport_fresh}s以内なら再開'
        )

    def _next_id(self):
        """リクエストIDを毎回変える。

        **同じ id で同じ内容を送り続けると、機体が重複とみなして無視する。**
        2026-09-02の実機実測: 指令値が完全に一定になった瞬間から実速度が0.0000m/sになり、
        値が変わった瞬間だけ動いた。テレオペでキーを押しっぱなしにすると Twist が
        一定値になるため、id を固定したままではまさにこの条件に入り、機体が動かない。
        unitree_ros2 同梱の例は id を設定しないので、そのままでは連続的な速度制御ができない。
        """
        return self.get_clock().now().nanoseconds

    def _on_set_enabled(self, request, response):
        """false: Move(0,0,0) と StopMove を1回ずつ送り、以降は Move を一切送らない(cmd_vel も無視)。
        true: 送るのを再開する。再開はゼロ速度のMoveから(止める前の指令は捨てる)。"""
        if not request.data:
            self._keep_time = time.monotonic()   # false はそれ自体「まだ止めておく」
        if request.data == self._enabled:
            response.success = True
            response.message = '送っている' if self._enabled else '止めている'
            response.message += '(変更なし)'
            return response
        if request.data:
            self._resume()
            self.get_logger().info('set_enabled(true): 送るのを再開する(ゼロ速度のMoveから)')
            response.message = '再開した'
        else:
            self._enabled = False
            self._waiting_logged = False
            # ゼロ速度と StopMove を1回ずつ(連投しない。理由は _on_timer を参照)。歩いている途中で
            # 呼ばれても止まりきるように、終わるときの stop_move() と同じく両方送る
            self.stop_move()
            self.get_logger().warn(
                'set_enabled(false): Move(0,0,0)とStopMoveを1回送った。以降はMoveを送らない(cmd_velも無視)')
            response.message = '止めた'
        response.success = True
        return response

    def _resume(self):
        # 止める前・止めている間の指令は使わない。次の cmd_vel が来るまではゼロ速度のMove。
        # _watchdog_triggered を立てておき、再開でStopMoveを重ねて送らない
        self._last_cmd = Twist()
        self._last_recv_time = None
        self._watchdog_triggered = True
        self._enabled = True
        self._keep_time = None

    def _on_keep_disabled(self, _msg):
        if not self._enabled:
            self._keep_time = time.monotonic()
            self._waiting_logged = False   # また途絶えたときにも「待つ」を出す

    def _on_sport_state(self, _msg):
        self._sport_time = time.monotonic()

    @staticmethod
    def _age(t, now):
        return None if t is None else now - t

    def _check_keep_disabled(self, now):
        """止めている間の保険。呼んだ側が落ちて「まだ止めておく」が途絶えたとき、
        純正が機体を持っているときだけ再開する。低レベル制御が持っている間
        (sportmodestate が来ない)は、指令がぶつかるので止めたまま待つ。"""
        if self._keep_timeout <= 0:
            return
        keep_age = self._age(self._keep_time, now)
        if keep_age is None or keep_age <= self._keep_timeout:
            return
        sport_age = self._age(self._sport_time, now)
        if sport_age is not None and sport_age <= self._sport_fresh:
            self.get_logger().warn(
                f'~/keep_disabled が {keep_age:.1f}s 途絶え、純正が機体を持っている'
                f'(sportmodestate {sport_age:.2f}s 前)→ 送るのを再開する(ゼロ速度のMoveから)')
            self._resume()
        elif not self._waiting_logged:
            self._waiting_logged = True
            self.get_logger().warn(
                f'~/keep_disabled が {keep_age:.1f}s 途絶えたが、sportmodestate が来ていない'
                '(低レベル制御が持っている?)→ 止めたまま待つ。来始めたら再開する')

    def _on_cmd_vel(self, msg):
        if not self._enabled:
            return
        self._last_cmd = msg
        self._last_recv_time = self.get_clock().now()
        if self._watchdog_triggered:
            self._watchdog_triggered = False
            self.get_logger().info('cmd_vel の受信が再開しました')

    def _on_timer(self):
        now = self.get_clock().now()
        if not self._enabled:
            self._check_keep_disabled(time.monotonic())
            if not self._enabled:
                return
        elapsed = None
        if self._last_recv_time is not None:
            elapsed = (now - self._last_recv_time).nanoseconds / 1e9

        if elapsed is None or elapsed > self._timeout:
            if not self._watchdog_triggered:
                self.get_logger().warn(
                    'cmd_vel watchdog triggered: no cmd_vel for '
                    f'{elapsed:.2f}s (limit {self._timeout}s), Move(0,0,0)'
                    if elapsed is not None else
                    'cmd_vel watchdog triggered: no cmd_vel received yet, Move(0,0,0)')
                self._watchdog_triggered = True
                # StopMove は遷移時に1回だけ送る。
                # **連投してはいけない**: 20Hzで送り続けると機体の移動指令の受け付けを
                # 妨げ、リモコン操作とも競合する(2026-09-02実機実測)。
                self._publish_stop_move()
            # 途絶えている間はゼロ速度のMoveだけを送る。停止は保ちつつ、指令が
            # 再開したときにすぐ動ける状態を維持する。
            vx, vy, vyaw = 0.0, 0.0, 0.0
        else:
            vx = _clamp_abs(self._last_cmd.linear.x, self._max_vx)
            vy = _clamp_abs(self._last_cmd.linear.y, self._max_vy)
            vyaw = _clamp_abs(self._last_cmd.angular.z, self._max_wz)

        self._publish_move(vx, vy, vyaw)

    def _publish_move(self, vx, vy, vyaw):
        req = Request()
        req.header.identity.id = self._next_id()
        req.header.identity.api_id = ROBOT_SPORT_API_ID_MOVE
        req.parameter = json.dumps({'x': vx, 'y': vy, 'z': vyaw})
        self._pub.publish(req)

    def _publish_stop_move(self):
        req = Request()
        req.header.identity.id = self._next_id()
        req.header.identity.api_id = ROBOT_SPORT_API_ID_STOP_MOVE
        self._pub.publish(req)

    def stop_move(self):
        """ゼロ速度と StopMove の両方を送る。どちらか一方では止まりきらない場合に備える。"""
        self._publish_move(0.0, 0.0, 0.0)
        self._publish_stop_move()


def main(args=None):
    # **rclpy既定のシグナルハンドラを使わない。**
    # 既定ではCtrl-Cでrclpyのコンテキストが先に落ち、spinが
    # ExternalShutdownExceptionを投げる。その時点でpublisherは無効になっているため、
    # 終了時に停止指令を送ろうとしても送れない(=最後の指令のまま機体が歩き続ける)。
    # ハンドラを無効化するとPython既定のSIGINT処理が働き、KeyboardInterruptが
    # 上がってくるだけでコンテキストは生きたままなので、停止指令を送ってから畳める。
    rclpy.init(args=args, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)

    # シグナルの扱いを明示的に決める。
    # - SIGINT: 非対話シェルのバックグラウンドジョブとして起動されるとSIG_IGNを
    #   継承してCtrl-Cが効かなくなるため、Python既定のハンドラへ戻す
    # - SIGTERM: `docker stop`等で飛んでくる。既定のままだと停止指令を出さずに
    #   即死するので、SIGINTと同じ経路(KeyboardInterrupt)に寄せる
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)

    node = CmdVelToSportNode()
    try:
        # **rclpy.spin()ではなく、短いタイムアウトのspin_onceを回す。**
        # 上記でrclpyのシグナルハンドラを外したので、Ctrl-CはPython既定の
        # KeyboardInterruptとして上がってくるが、Pythonのシグナル処理は
        # バイトコードの切れ目でしか走らない。spin()はC側で待ち続けるため
        # そのままではCtrl-Cが配送されず、ノードが終了しなくなる。
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # 停止指令を出し終えるまで割り込みを受け付けない。止まらないように見えて
        # Ctrl-Cを連打すると、2回目のKeyboardInterruptでここを抜けて停止指令が届かない。
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        # shutdown前に停止指令を出す。これを送らないと、最後の指令のまま歩き続ける恐れがある。
        # publish直後にプロセスが終わると送信が完了しないことがあるので少し待つ。
        if rclpy.ok() and not node._enabled:
            # ~/set_enabled(false) で止めている間は、止めたときにStopMoveを送り済みで、
            # 機体は低レベル制御に渡っている。終了時もMoveは送らない
            node.get_logger().info('送るのを止めている間に終了した。停止指令は送らない(止めたときに送り済み)')
        elif rclpy.ok():
            node.stop_move()
            time.sleep(0.2)
        else:
            # rclpyのシグナルハンドラを外しているので、このプロセス内でshutdownを
            # 呼ぶ箇所は無い。それでもここに来た場合はpublisherが無効で停止指令を送れない
            node.get_logger().error(
                'rclpyが先に終了していたため停止指令を送れなかった。'
                'estop.sh を実行するかリモコンで止めること')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
