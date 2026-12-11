"""NaVILA の学習データを、パネル検出ノードの出力から自動で作る(機体には何も送らない)。

「鋼板まで歩いて手前で止まる」型の指示に対して、各時点の正解アクションを**検出ノードの ~/guidance**
(方位角と距離から決めた turn left N degree / move forward N cm / stop)から取る。手作業のラベルは要らない。
接近制御で機体が鋼板へ寄っていく間に動かしておけば、1回の接近が1エピソードになる。
人がリモコンで歩かせても同じように記録できる(その場合は ~/record で開始・終了する)。

出力は ~/navila_setup/scripts/25_collect_training_data_real.py と同じ形式(NaVILA の LoRA 学習にそのまま足せる):
  <out_dir>/labels_real.jsonl                     1行=1サンプル {video_id, frames[8], q, a}
  <out_dir>/<サンプルID>/frame_00.png..frame_07.png  開始からの全フレームを均等に間引いた7枚+最新1枚(公式と同じ)
  <out_dir>/_episodes/<エピソードID>/NNNN.jpg       エピソードの全フレーム(後で作り直せるように)
  <out_dir>/_samples.csv                          サンプルごとの方位・距離・区間(確認用)

| 種別 | 名前 | 型 | 内容 |
|---|---|---|---|
| 購読 | /panel_detector_node/image_raw/compressed | CompressedImage | 枠なしの画像 |
| 購読 | /panel_detector_node/guidance | String | 正解アクション(検出中だけ来る) |
| 購読 | /panel_detector_node/diagnostics | DiagnosticArray | 方位・距離(記録用) |
| 購読 | ~/record | Bool | true で開始、false で終了(stop のサンプルは作らない) |
| 購読 | ~/finish | Empty | 「着いた」として終了。最後に stop のサンプルを1つ作る |
| 購読 | /marker_approach_node/enable, /state | Bool, String | follow_approach:=true のとき、接近の有効化で開始・「完了」で終了 |

エピソードの終わり方と stop のラベル:
  - 接近制御が「完了」になったとき、最後に見えた距離が standoff + stop_margin 以内なら「着いた」とみなして
    stop のサンプルを作る。それより遠くで終わった(見失い・打ち切り)なら作らない
  - 立位では縦板まで約0.6mより近い鋼板は画面から外れるので、**着いた時点の画像に鋼板が写っていないことがある**。
    それでも履歴の画像には近づく様子が残る。これで stop を学習できるかは未検証

鋼板が見えていない間(guidance が来ない間)はサンプルを作らない。「探す」動きの正解は別に決める必要がある。
"""
import csv
import json
import os
import random
import time

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, Empty, String

STOP_TEXT = "I think I should stop because I have finished the instruction."
DEFAULT_INSTRUCTIONS = [
    "Walk to the steel plate on the floor and stop in front of it.",
    "Go to the steel plate lying on the floor and stop when you are close to it.",
    "Find the steel plate on the floor, walk towards it, and stop in front of it.",
    "Move to the metal plate on the floor and stop right before it.",
]


def sample_history(frames, num_frames=8):
    """公式(navila_trainer.py の sample_and_pad_images)と同じ: 開始からの全フレームを均等に間引いた
    num_frames-1 枚 + 最新1枚。足りないときは黒画像を前に詰める。"""
    frames = list(frames)
    if len(frames) < num_frames:
        frames = [np.zeros_like(frames[0])] * (num_frames - len(frames)) + frames
    idx = np.linspace(0, len(frames) - 1, num=num_frames - 1, endpoint=False, dtype=int)
    return [frames[i] for i in idx] + [frames[-1]]


class NavilaLogger(Node):

    def __init__(self):
        super().__init__('navila_logger_node')
        d = self.declare_parameter
        d('out_dir', '~/navila_setup/training_data_real_target')
        d('instructions', DEFAULT_INSTRUCTIONS)   # エピソードごとに1つ選ぶ
        d('frame_period', 0.2)                    # 画像を貯める間隔[s]
        d('sample_period', 1.5)                   # サンプルを作る間隔[s]
        d('num_frames', 8)
        d('standoff', 0.65)                       # 検出ノードの standoff と合わせる
        d('stop_margin', 0.35)                    # 完了時、最後の距離が standoff+これ以内なら stop を作る[m]
        d('follow_approach', True)
        d('detector', '/panel_detector_node')
        g = lambda n: self.get_parameter(n).value
        self.out_dir = os.path.expanduser(g('out_dir'))
        self.instructions = list(g('instructions'))
        self.frame_period, self.sample_period = g('frame_period'), g('sample_period')
        self.num_frames, self.standoff, self.stop_margin = g('num_frames'), g('standoff'), g('stop_margin')
        os.makedirs(self.out_dir, exist_ok=True)
        self.follow = g('follow_approach')
        self.state_seen = False        # このエピソードで接近制御の状態を受け取ったか
        self.last_state_t = 0.0
        self.started_at = 0.0

        self.recording = False
        self.frames = []
        self.last_frame_t = 0.0
        self.last_sample_t = 0.0
        self.guidance = None            # (時刻, 文)
        self.diag = {}
        self.last_seen_dist = None
        self.state = ''
        self.ep_id, self.instruction, self.n_samples = None, None, 0
        self.session = time.strftime('%m%d_%H%M%S')
        self.n_ep = 0

        det = g('detector')
        self.create_subscription(CompressedImage, det + '/image_raw/compressed', self.on_image, 5)
        self.create_subscription(String, det + '/guidance', self.on_guidance, 10)
        self.create_subscription(DiagnosticArray, det + '/diagnostics', self.on_diag, 10)
        self.create_subscription(Bool, '~/record', lambda m: self.start() if m.data else self.end(False, '外部からの終了'), 5)
        self.create_subscription(Empty, '~/finish', lambda m: self.end(True, '外部からの「着いた」'), 5)
        if g('follow_approach'):
            self.create_subscription(Bool, '/marker_approach_node/enable',
                                     lambda m: self.start() if m.data else self.end(False, '接近の停止指示'), 5)
            self.create_subscription(String, '/marker_approach_node/state', self.on_state, 10)
        self.get_logger().info(f'NaVILAデータ記録 準備完了 out_dir={self.out_dir} '
                               f'(開始: ~/record に true、または接近制御の有効化)')

    # ---- 入力 ----
    def on_guidance(self, msg):
        self.guidance = (time.time(), msg.data)

    def on_diag(self, msg):
        self.diag = {k.key: k.value for k in msg.status[0].values}
        if self.diag.get('distance'):
            self.last_seen_dist = float(self.diag['distance'])

    def on_state(self, msg):
        self.state = msg.data
        self.state_seen = True
        self.last_state_t = time.time()
        if self.recording and msg.data == '完了':
            reached = self.last_seen_dist is not None and self.last_seen_dist <= self.standoff + self.stop_margin
            self.end(reached, f'接近制御が完了(最後の距離 {self.last_seen_dist})')

    def on_image(self, msg):
        if not self.recording:
            return
        now = time.time()
        if now - self.last_frame_t < self.frame_period:
            return
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        self.last_frame_t = now
        self.frames.append(img)
        # 接近に連動して記録するときは、接近制御が実際に動いている(状態が届いた)ことを確かめてからサンプルを作る。
        # 12/1: 接近制御が起動に失敗していたのに有効化の信号だけで記録が始まり、機体が動かないまま63件たまった
        if self.follow and not self.state_seen:
            if now - self.started_at > 5.0:
                self.recording = False
                self.frames = []
                self.get_logger().warn(f'エピソード {self.ep_id} を取り消しました: 接近制御の状態が5秒届きません(起動していない可能性)')
            return
        fresh = self.guidance is not None and now - self.guidance[0] < 0.5
        if fresh and now - self.last_sample_t >= self.sample_period and len(self.frames) >= 3:
            self.last_sample_t = now
            self.write_sample(self.guidance[1])

    # ---- エピソード ----
    def start(self):
        if self.recording:
            return
        self.n_ep += 1
        self.ep_id = f'tgt_{self.session}_{self.n_ep:02d}'
        self.instruction = random.choice(self.instructions)
        self.frames, self.n_samples = [], 0
        self.last_frame_t = self.last_sample_t = 0.0
        self.guidance, self.last_seen_dist = None, None
        # 状態の通知が有効化の通知より先に届くことがあるので、直前1秒以内に届いていれば受け取り済みとする
        self.state_seen = time.time() - self.last_state_t < 1.0
        self.started_at = time.time()
        self.recording = True
        self.get_logger().info(f'エピソード開始 {self.ep_id}: "{self.instruction}"')

    def end(self, reached, reason):
        if not self.recording:
            return
        self.recording = False
        if reached and self.frames:
            self.write_sample(STOP_TEXT)
        ed = os.path.join(self.out_dir, '_episodes', self.ep_id)
        os.makedirs(ed, exist_ok=True)
        for j, f in enumerate(self.frames):
            cv2.imwrite(os.path.join(ed, f'{j:04d}.jpg'), f, [cv2.IMWRITE_JPEG_QUALITY, 92])
        self.get_logger().info(f'エピソード終了 {self.ep_id}: {reason}  サンプル{self.n_samples}件・全{len(self.frames)}枚'
                               f'{"(最後に stop を追加)" if reached else "(stop なし)"}')

    def write_sample(self, answer):
        sid = f'{self.ep_id}_{self.n_samples:02d}'
        sd = os.path.join(self.out_dir, sid)
        os.makedirs(sd, exist_ok=True)
        for j, f in enumerate(sample_history(self.frames, self.num_frames)):
            cv2.imwrite(os.path.join(sd, f'frame_{j:02d}.png'), f)
        rec = {'video_id': sid, 'frames': [f'{sid}/frame_{j:02d}.png' for j in range(self.num_frames)],
               'q': self.instruction, 'a': answer}
        with open(os.path.join(self.out_dir, 'labels_real.jsonl'), 'a', encoding='utf-8') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        p = os.path.join(self.out_dir, '_samples.csv')
        new = not os.path.exists(p)
        with open(p, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['sample_id', 'time', 'answer', 'n_episode_frames', 'bearing_deg', 'distance',
                            'distance_source', 'approach_state'])
            w.writerow([sid, time.strftime('%H:%M:%S'), answer, len(self.frames), self.diag.get('bearing_deg', ''),
                        self.diag.get('distance', ''), self.diag.get('distance_source', ''), self.state])
        self.n_samples += 1


def main():
    rclpy.init()
    node = NavilaLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.end(False, 'ノード終了')
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
