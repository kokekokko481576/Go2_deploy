"""防撓パネル(鋼板)検出の中身。**ROSに依存しない**(画像フォルダで単体試験できる)。

  OnnxPanelDetector : YOLOv8(ONNX)の推論。torch/ultralytics は要らない(onnxruntime のみ)
  Geometry          : 画素 -> 方位角、床面仮定での位置
  lidar_range       : 検出枠の方位の範囲にある LiDAR 点から距離
  TargetFilter      : 数フレーム続けて見えたときだけ「検出」とする
  guidance_text     : NaVILA と同じ形式の中位行動

座標は REP-103(x=前, y=左, z=上)。方位角は左が正。

## 距離の出し方と限界(2026-11-30 時点、実機での突き合わせは未実施)

- 床面仮定(ground): 検出枠の下辺の中点を床の点とみなし、カメラ高さから位置を出す。
  **枠が画面の下端で切れていると使えない**(板の手前の縁が画面の外。実際はもっと近い)。
  カメラ高さ0.33mなら、床が見えるのはカメラから約0.69mより遠くだけ。
- LiDAR(lidar): 枠の方位の範囲で、床より少し高い点の、いちばん手前のかたまりまでの距離。
  **測っているのは縦板(防撓材)までの距離**で、床面仮定(板の手前の縁)とは基準が違う。
  2026-11-30、伏せ・縦板まで約0.9mで、枠の方位の中にだけ床から4〜7cm高い点が約100点出ることを確認。
"""
import math

import numpy as np


def letterbox(img, size=640):
    """縦横比を保って size x size に収める。戻り値: 画像, 倍率, 左余白, 上余白。"""
    import cv2
    h, w = img.shape[:2]
    r = min(size / w, size / h)
    nw, nh = int(round(w * r)), int(round(h * r))
    out = np.full((size, size, 3), 114, np.uint8)
    px, py = (size - nw) // 2, (size - nh) // 2
    out[py:py + nh, px:px + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, r, px, py


def nms(boxes, scores, iou_thr):
    order = np.argsort(-scores)
    keep = []
    while len(order):
        i = order[0]
        keep.append(i)
        if len(order) == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        yy1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        xx2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        yy2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
        a = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1])
        b = (boxes[rest, 2] - boxes[rest, 0]) * (boxes[rest, 3] - boxes[rest, 1])
        order = rest[inter / (a + b - inter + 1e-9) < iou_thr]
    return keep


class OnnxPanelDetector:
    """YOLOv8 の ONNX(出力 [1, 4+クラス数, 8400])。BGR画像 -> [(conf, x1, y1, x2, y2), ...] 画素単位。"""

    def __init__(self, model_path, conf=0.4, iou=0.5, providers=None):
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 4
        self.sess = ort.InferenceSession(model_path, opts, providers=providers or ['CPUExecutionProvider'])
        self.inp = self.sess.get_inputs()[0].name
        self.size = int(self.sess.get_inputs()[0].shape[2])
        self.conf, self.iou = conf, iou

    def detect(self, bgr):
        img, r, px, py = letterbox(bgr, self.size)
        x = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        out = self.sess.run(None, {self.inp: np.ascontiguousarray(x)})[0][0]  # [4+nc, N]
        scores = out[4:].max(axis=0)
        m = scores >= self.conf
        if not m.any():
            return []
        cx, cy, w, h = out[0, m], out[1, m], out[2, m], out[3, m]
        boxes = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], 1)
        boxes[:, [0, 2]] = (boxes[:, [0, 2]] - px) / r
        boxes[:, [1, 3]] = (boxes[:, [1, 3]] - py) / r
        H, W = bgr.shape[:2]
        boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, W - 1)
        boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, H - 1)
        s = scores[m]
        return [(float(s[i]), *map(float, boxes[i])) for i in nms(boxes, s, self.iou)]


class Geometry:
    """歪み補正後の画像のピンホールモデル。pitch は下向きが正[rad]。"""

    def __init__(self, fx, fy, cx, cy, width, height, pitch=0.0):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.w, self.h, self.pitch = width, height, pitch

    def bearing(self, u):
        return math.atan2(-(u - self.cx), self.fx)

    def ray(self, u, v):
        """画素の視線ベクトル(カメラ座標 x前 y左 z上、ピッチ補正済み)。"""
        x, y, z = 1.0, -(u - self.cx) / self.fx, -(v - self.cy) / self.fy
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        return (c * x + s * z, y, -s * x + c * z)

    def ground_point(self, u, v, cam_height):
        """画素が床の点だとして、カメラ直下を原点にした床上の位置(x, y)。水平より上なら None。"""
        x, y, z = self.ray(u, v)
        if z > -0.03:  # ほぼ水平(約2度未満)は遠すぎて当てにならない
            return None
        s = cam_height / -z
        return (s * x, s * y)

    def min_ground_range(self, cam_height):
        """画面の下端に写る床までの距離。これより近い床は見えない。"""
        p = self.ground_point(self.cx, self.h - 1, cam_height)
        return math.hypot(*p) if p else float('inf')


def fit_floor(pts):
    """base_link 座標の点群から、前方の床の平面 z = a*x + b*y + c を求める。戻り値 (a, b, c)。足りなければ None。

    機体が前後に傾いていると床は水平に見えない(伏せで 1m 先が約3cm 下がっていた)ので、高さの定数ではなく
    平面で持つ。物体に引っ張られないよう、残差の小さい点だけで当てはめ直す。"""
    if pts is None or len(pts) < 100:
        return None
    m = (pts[:, 0] > 0.3) & (pts[:, 0] < 2.0) & (np.abs(pts[:, 1]) < 1.0)
    q = pts[m]
    if len(q) < 60:
        return None
    q = q[q[:, 2] <= np.percentile(q[:, 2], 60)]      # 高い点(物体)を先に落とす
    coef = None
    for _ in range(3):
        A = np.c_[q[:, 0], q[:, 1], np.ones(len(q))]
        coef, *_ = np.linalg.lstsq(A, q[:, 2], rcond=None)
        res = q[:, 2] - A @ coef
        keep = np.abs(res) < max(0.02, 1.5 * np.std(res))
        if keep.sum() < 50:
            break
        q = q[keep]
    return tuple(float(v) for v in coef)


def floor_z_at(floor, x, y):
    a, b, c = floor
    return a * x + b * y + c


def lidar_range(pts, b_lo, b_hi, cam_xyz, floor, margin=math.radians(2.0),
                z_min=0.06, z_max=0.30, r_min=0.15, r_max=4.0, bin_w=0.15, min_points=10, top_min=0.08, top_points=3):
    """検出枠の方位の範囲 [b_lo, b_hi](カメラから見た方位、rad)にある「床より z_min〜z_max 高い点」のうち、
    **いちばん手前のかたまり**までの水平距離(カメラ基準)。戻り値: (距離, そのかたまりの点数)。

    枠の方位には奥の箱や壁も入るので、全体の分位ではなく手前から探す: 幅 bin_w の区間に min_points 以上
    集まっていて、そのうち top_points 個以上が床から top_min 以上の高さにある最初の距離を取り、その区間の
    中央値を返す。鋼板では縦板(防撓材、高さ約10cm)までの距離になる(ベース板は床から数cmなので床と区別できない)。

    しきい値の根拠(2026-12-01、立位の点群): 鋼板の無い方位でも、1.0〜1.6m の床の点は床から 3〜4cm 高く
    出るものが1秒に数十点ある(6cm を超える点は無い)。z_min=0.04 のときは、これを縦板と取り違えて距離が
    手前へ飛んだ(左前1.7mの鋼板で 1.69→1.45→1.13m)。縦板の点は 6cm 超が1秒に20〜50点ある。

    r_min / r_max で探す範囲を絞れる。縦板の点が少ないとき、手前に何も見つからず奥の箱や壁を拾うことが
    あったので、呼ぶ側で床面仮定の距離から範囲を絞ること。"""
    if pts is None or floor is None or len(pts) == 0:
        return None, 0
    x = pts[:, 0] - cam_xyz[0]
    y = pts[:, 1] - cam_xyz[1]
    az = np.arctan2(y, x)
    rr = np.hypot(x, y)
    hz = pts[:, 2] - floor_z_at(floor, pts[:, 0], pts[:, 1])
    m = (az >= b_lo - margin) & (az <= b_hi + margin) & (hz >= z_min) & (hz <= z_max) & (rr >= r_min) & (rr <= r_max)
    order = np.argsort(rr[m])
    r = rr[m][order]
    hh = hz[m][order]
    if len(r) < min_points:
        return None, len(r)
    cnt = np.searchsorted(r, r + bin_w, side='right') - np.arange(len(r))
    for i in np.nonzero(cnt >= min_points)[0]:
        seg = slice(i, i + cnt[i])
        if (hh[seg] >= top_min).sum() >= top_points:
            return float(np.median(r[seg])), int(cnt[i])
    return None, len(r)


class TargetFilter:
    """直近 window 回のうち need 回以上見えたら「検出」。

    追う対象は**画面の中央にいちばん近い枠**。ただし前回追っていた枠が残っていれば、ほかの枠が
    画面幅の15%以上中央寄りにならない限り乗り換えない(2枚が左右対称に写っても行き来しない)。
    2026-11-30: 以前は「前回に近い枠」を無条件に優先していたため、画面の隅に置きっぱなしの鋼板を
    先に見つけると、正面に置いた鋼板へ移らなかった。"""

    def __init__(self, need=3, window=5):
        self.need, self.window = need, window
        self.hist = []
        self.last_center = None

    def update(self, dets, width):
        """dets: [(conf, x1, y1, x2, y2)]、width: 画像の幅。戻り値: 追う枠 または None。"""
        tgt = None
        if dets:
            off = lambda d: abs((d[1] + d[3]) / 2 - width / 2)
            best = min(dets, key=off)
            tgt = best
            if self.last_center is not None:
                lx, ly = self.last_center
                prev = min(dets, key=lambda d: math.hypot((d[1] + d[3]) / 2 - lx, (d[2] + d[4]) / 2 - ly))
                moved = math.hypot((prev[1] + prev[3]) / 2 - lx, (prev[2] + prev[4]) / 2 - ly)
                if moved < 0.2 * width and off(prev) - off(best) < 0.15 * width:
                    tgt = prev
            self.last_center = ((tgt[1] + tgt[3]) / 2, (tgt[2] + tgt[4]) / 2)
        self.hist = (self.hist + [tgt is not None])[-self.window:]
        if sum(self.hist) == 0:
            self.last_center = None
        return tgt if sum(self.hist) >= self.need else None


def guidance_text(bearing, dist, standoff=0.65, turn_tol=math.radians(10.0)):
    """NaVILA と同じ形式の中位行動(学習データの正解づけに使う)。dist は目標までの距離[m]、不明なら None。"""
    if abs(bearing) > turn_tol:
        deg = min(45, max(15, int(round(abs(math.degrees(bearing)) / 15.0)) * 15))
        return f"The next action is turn {'left' if bearing > 0 else 'right'} {deg} degree."
    if dist is None:
        return "The next action is move forward 25 cm."
    rest = dist - standoff
    if rest < 0.125:
        return "I think I should stop because I have finished the instruction."
    cm = min(75, max(25, int(round(rest * 100 / 25.0)) * 25))
    return f"The next action is move forward {cm} cm."
