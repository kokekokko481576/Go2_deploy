"""鋼板(縦板)の位置と向きを LiDAR の点群から出す処理と、横付けまでの移動計画。**ROSに依存しない**。2026-12-03

  fit_line          : 床より少し高い点への直線当てはめ(外れ値を落とす)
  plate_front       : 正面に見えている鋼板(検出枠の方位と距離で点を選ぶ)
  plate_side        : 機体の横にある鋼板(横付け後の確認用。検出枠は使わない)
  plan_side_approach: 正面で止まった位置から、鋼板に横付けするまでの動き(旋回→直進→旋回→直進)

座標は base_link(x=前, y=左)。角度は左回りが正。

## 根拠(2026-12-03 の実機の点群)

- 正面で止まった後の点群2秒ぶんで、縦板の向きは正面の回 +0.5度・斜めの回 -28度。2秒ぶんどうしの差は1度以内、
  0.5秒ぶんだと ±5度。**見えるのは縦板の一部(0.35〜0.41m)**で、長手方向の中心は当てにならない
- 横付け(足の列から部材の縁まで 0.20m / 0.30m)で、機体中心から縦板まで 0.493m / 0.646m。0.5秒ぶんで ±1.5cm、
  向きは ±1〜3度。0.5秒で 64〜113点
- 正面では LiDAR の距離が巻尺より約0.20m 長く出るので補正している(panel_detector_node の lidar_bias_stand)。
  **横ではこの補正を入れるとつじつまが合わない**ので入れない。なぜ向きで違うのかは分かっていない

## 未確認

- 計画どおりに動かしたことはまだ無い(見えない区間の移動精度、旋回の精度)
- 歩いて止まった後は、正面の LiDAR 距離が巻尺よりさらに 4〜10cm 長く出た(原因未特定)。計画の前後方向にそのまま乗る
"""
import math

import numpy as np

from panel_detection_ros.panel_core import floor_z_at

# 機体の寸法(Go2)。足の列は中心から左右 0.142m(股関節の横ずれ0.0465 + 太もも0.0955)
FOOT_Y = 0.142
BODY_HALF_LEN = 0.35
BODY_HALF_WID = 0.155
# 点群(/utlidar/cloud_base)の x は、機体中心から見て約0.19m 前へずれている(12/3 の横付け2本: 巻尺では縦板の中央が
# 機体中心の0.1m前、点群では0.28m前。補正後は 08:35〜08:47 の4本で「真横」と一致)。横の測定では x からこの量を引く。
# **12/4 訂正**: 「正面の距離が巻尺より約0.20m長く出るのと同じ量」と書いていたが、正面の巻尺は鋼板の手前の縁
# (縦板より0.14m手前)に当てていた。縦板に対する正面の差は立位・静止で約0.06mで、この0.19mとは合わない。
# 正面と横でなぜ違うのかは分かっていない。この値の根拠は、横付け後の前後位置の実測だけ
CLOUD_X_SHIFT = 0.19


def fit_line(xy, min_points=12, min_len=0.15, tol=0.025, gap=0.15, iters=200):
    """点(Nx2)に直線を当てはめる。足りなければ None。

    そばにある別の物(人の足、箱)の点が混ざっても引っ張られないよう、(1)2点を選んで引いた直線のうち、
    tol 以内の点がいちばん多いものを取る (2)その点だけで当てはめ直す (3)直線に沿って gap 以上あいた所で
    切り、点のいちばん多いひと続きだけを残す。
    (12/3: 全点の主軸から外れ値を落とす方法では、正面の鋼板 +0.5度 が、右奥の物に引かれて -35度 と出た)

    戻り値: {'c': 中心(x,y), 'd': 向きの単位ベクトル(x成分が正), 'n': 点数, 'len': 直線に沿った長さ[m],
             'res': 直線からのばらつき[m], 's0','s1': 中心から両端までの距離(向きに沿って)}"""
    q = np.asarray(xy, float)
    if len(q) < min_points:
        return None
    rng = np.random.default_rng(0)             # 同じ点群なら同じ結果になるよう固定
    best = None
    for _ in range(iters):
        i, j = rng.integers(0, len(q), 2)
        v = q[j] - q[i]
        L = np.hypot(*v)
        if L < 0.08:
            continue
        nrm = np.array([-v[1], v[0]]) / L
        inl = np.abs((q - q[i]) @ nrm) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < min_points:
        return None
    q = q[best]
    for _ in range(2):
        c = q.mean(0)
        _, _, vt = np.linalg.svd(q - c)
        d = vt[0]
        s = (q - c) @ d
        order = np.argsort(s)
        cuts = np.nonzero(np.diff(s[order]) > gap)[0]
        if len(cuts) == 0:
            break
        groups = np.split(order, cuts + 1)
        q = q[max(groups, key=len)]
        if len(q) < min_points:
            return None
    c = q.mean(0)
    _, _, vt = np.linalg.svd(q - c)
    d = vt[0]
    if d[0] < 0:
        d = -d
    s = (q - c) @ d
    s0, s1 = float(s.min()), float(s.max())
    if s1 - s0 < min_len:
        return None
    return {'c': (float(c[0]), float(c[1])), 'd': (float(d[0]), float(d[1])), 'n': int(len(q)),
            'len': s1 - s0, 'res': float(np.std((q - c) @ np.array([-d[1], d[0]]))), 's0': s0, 's1': s1}


def _raised(pts, floor, z_min, z_max):
    hz = pts[:, 2] - floor_z_at(floor, pts[:, 0], pts[:, 1])
    return (hz >= z_min) & (hz <= z_max)


def plate_front(pts, floor, cam_xyz, b_lo, b_hi, r_raw, bias, b_center=None, margin=math.radians(3.0),
                r_before=0.25, r_after=0.30, z_min=0.06, z_max=0.25):
    """正面に見えている鋼板の縦板の位置と向き(base_link)。

    b_lo, b_hi: 検出枠の左右端の方位(カメラから、rad)。r_raw: lidar_range が返した補正前の距離(カメラから)。
    bias: 正面の距離の補正[m]。点をカメラへ向かって bias だけ寄せてから当てはめる(距離の補正と同じ扱い)。

    戻り値: fit_line の内容に加えて
      'axis_deg': 縦板の長手の向き。**0 = 機体に正対(長手が機体の左右方向)**、正 = 左端が奥
      'dist'    : 機体中心から縦板の直線までの垂直距離[m]
      'aim'     : 検出枠の中心の方位(b_center)の視線が縦板の直線と交わる点(x,y)。LiDAR に写るのは縦板の一部
                  (12/3: 0.26〜0.32m)なので、縦板の中心はこちらを使う。b_center が無ければ点の中心"""
    if pts is None or floor is None or r_raw is None or len(pts) == 0:
        return None
    x = pts[:, 0] - cam_xyz[0]
    y = pts[:, 1] - cam_xyz[1]
    az = np.arctan2(y, x)
    rr = np.hypot(x, y)
    m = ((az >= b_lo - margin) & (az <= b_hi + margin) & (rr >= r_raw - r_before) & (rr <= r_raw + r_after)
         & _raised(pts, floor, z_min, z_max))
    if m.sum() < 12:
        return None
    k = np.clip((rr[m] - bias) / rr[m], 0.05, None)
    xy = np.c_[cam_xyz[0] + x[m] * k, cam_xyz[1] + y[m] * k]
    f = fit_line(xy)
    if f is None:
        return None
    out = _describe(f, front=True)
    out['aim'] = out['c']
    if b_center is not None:
        ray = np.array([math.cos(b_center), math.sin(b_center)])
        d = np.array(f['d'])
        nrm = np.array([-d[1], d[0]])
        den = ray @ nrm
        if abs(den) > 0.2:                      # 視線が縦板とほぼ平行なら交点は当てにならない
            t = ((np.array(f['c']) - np.array(cam_xyz[:2])) @ nrm) / den
            if t > 0:
                out['aim'] = (float(cam_xyz[0] + ray[0] * t), float(cam_xyz[1] + ray[1] * t))
    return out


def fit_floor_local(pts, mask):
    """mask で選んだ範囲の床の平面 z = a*x + b*y + c。足りなければ None。

    panel_core.fit_floor は機体の前方(x 0.3〜2.0m)だけで当てはめる。その平面を横や後ろへ延ばすと数cm ずれる
    (12/3 の横付け後: 機体の横の x<0.15m で縦板の点が 5〜7cm にしか見えず、縦板の後ろ半分が切れた)。"""
    q = pts[mask]
    if len(q) < 80:
        return None
    q = q[q[:, 2] <= np.percentile(q[:, 2], 60)]
    coef = None
    for _ in range(3):
        A = np.c_[q[:, 0], q[:, 1], np.ones(len(q))]
        coef, *_ = np.linalg.lstsq(A, q[:, 2], rcond=None)
        res = q[:, 2] - A @ coef
        keep = np.abs(res) < max(0.015, 1.5 * np.std(res))
        if keep.sum() < 60:
            break
        q = q[keep]
    return tuple(float(v) for v in coef)


def plate_side(pts, floor, side, x_min=-0.6, x_max=0.9, y_min=0.25, y_max=1.0, z_min=0.08, z_max=0.30):
    """機体の横にある縦板の位置と向き(base_link)。side: +1 = 左、-1 = 右。距離の補正はしない。

    z_min は 0.08(12/3: 0.05 だと、機体の横〜後ろの床の点が 5〜7cm 高く出て縦板の直線に混ざり、見えた範囲が
    1.1m に伸びて距離が 2cm・向きが 3度ずれた。床の平面は前方の点で当てはめているので、横・後ろは合わない)。

    戻り値: fit_line の内容に加えて
      'rel_deg': 縦板の長手が機体の前後方向から何度回っているか。**0 = 平行**、正 = 前側が左へ開く
      'dist'   : 機体中心から縦板の直線までの垂直距離[m]
      'x0','x1': 見えている縦板の前後の範囲(機体の x)"""
    if pts is None or len(pts) == 0:
        return None
    # 床は横の範囲だけで当てはめ直す(前方の平面を延ばすとずれる)。できなければ渡された平面を使う
    local = fit_floor_local(pts, (side * pts[:, 1] >= y_min - 0.05) & (side * pts[:, 1] <= y_max + 0.3)
                            & (pts[:, 0] >= x_min - 0.2) & (pts[:, 0] <= x_max + 0.2))
    floor = local or floor
    if floor is None:
        return None
    # 手前から探す: 横の範囲を 0.2m ずつ広げ、最初に直線が見つかった所で止める。
    # (12/3 08:39: 鋼板は 0.5m にあるのに、その奥 0.98m の長い物(864点)のほうが点が多く、そちらを選んだ)
    raised = _raised(pts, floor, z_min, z_max) & (pts[:, 0] >= x_min) & (pts[:, 0] <= x_max) & (side * pts[:, 1] >= y_min)
    y_hi = min(y_max, y_min + 0.35)
    while True:
        xy = pts[raised & (side * pts[:, 1] <= y_hi)][:, :2].astype(float)
        xy[:, 0] -= CLOUD_X_SHIFT
        f = None
        for _ in range(3):
            f = fit_line(xy, min_points=20, min_len=0.2)
            # 機体の前後方向から40度以上回った直線は縦板ではない(12/3 08:57: 機体の前0.5mを横切る物を拾い、
            # 「平行から-88.6度」と出た)。その直線の点を除いて探し直す
            if f is None or abs(math.degrees(math.atan2(f['d'][1], f['d'][0]))) <= 40.0:
                break
            c, d = np.array(f['c']), np.array(f['d'])
            xy = xy[np.abs((xy - c) @ np.array([-d[1], d[0]])) > 0.06]
            f = None
        if f is not None:
            # 横の範囲で切ると、斜めの縦板は端が欠けて向きと距離がずれる。見つけた直線の近く(±0.10m)の点を
            # 範囲の制限なしで集めて当てはめ直す
            al = pts[raised][:, :2].astype(float)
            al[:, 0] -= CLOUD_X_SHIFT
            c, d = np.array(f['c']), np.array(f['d'])
            band = (np.abs((al - c) @ np.array([-d[1], d[0]])) <= 0.10) & ((al - c) @ d >= f['s0'] - 0.3) & ((al - c) @ d <= f['s1'] + 0.3)
            f2 = fit_line(al[band], min_points=20, min_len=0.2)
            return _describe(f2 or f, front=False)
        if y_hi >= y_max:
            return None
        y_hi = min(y_max, y_hi + 0.2)


def _describe(f, front):
    cx, cy = f['c']
    dx, dy = f['d']
    out = dict(f)
    out['dist'] = abs(-dy * cx + dx * cy)
    if front:
        # 長手の向きを「機体の左右方向(y)からのずれ」で表す
        if dy < 0:
            dx, dy = -dx, -dy
        out['axis_deg'] = math.degrees(math.atan2(dx, dy))
    else:
        out['rel_deg'] = math.degrees(math.atan2(dy, dx))
        out['x0'], out['x1'] = cx + f['s0'] * dx, cx + f['s1'] * dx
    return out


def side_gap(dist, edge_to_plate):
    """機体中心から縦板までの距離を「足の列から部材の縁まで」のすき間に直す。edge_to_plate: 部材の縁から縦板まで[m]。"""
    return dist - FOOT_Y - edge_to_plate


def plan_side_approach(cx, cy, axis_deg, side_distance, plate_on='right', lead_in=0.0, along=0.0,
                       plate_half_len=0.35, clearance=0.45, edge_to_plate=0.15, turn_radius=0.30):
    """正面で止まっている機体(原点、+x 向き)から、鋼板に横付けするまでの動きを決める。

    cx, cy, axis_deg: plate_front の中心と向き。
    side_distance   : 横付けしたときの、機体中心から縦板までの距離[m]。
    plate_on        : 横付けしたとき鋼板が機体のどちら側に来るか('right' / 'left' / 'auto' = 旋回の合計が小さい側)。
    lead_in         : 鋼板に沿って最後に直進する距離[m]。この直進の手前の点(進入点)へ先に向かう。
                      **0(既定)なら横付け位置へ直行し、そこで鋼板と平行になるまで回る**(動きは旋回→直進→旋回の3つ)。
                      直行は動きが少ないが、横付け位置でその場旋回するので、部材の縁との間に機体が回れる余裕が要る
                      (turn_radius: 足が描く円 0.24m + 余裕。胴体の角は 0.38m だが、縦板は高さ約0.1mで胴体の下を通る。
                      12/3 の実走行2本は中心→縦板 0.68m でその場旋回し、接触なし)。余裕が無いときは lead_in を付ける。
    edge_to_plate   : 部材の縁(機体側)から縦板まで[m]。その場旋回の余裕の検査に使う。
    along           : 止まる位置を、縦板の中心から進行方向へずらす量[m](正 = 中心を通り過ぎる)。

    動き: (1)その場で turn1 だけ回る (2)drive1 直進して進入点へ (3)turn2 回って鋼板と平行になる
          (4)drive2 直進して鋼板の横で止まる。

    戻り値: {'turn1_deg','drive1','turn2_deg','drive2', 'goal': (x,y), 'entry': (x,y), 'heading_deg': 最終の向き,
             'clear1','clear2': 区間(2)(4)で機体中心が縦板にいちばん近づく距離[m], 'ok': bool, 'notes': [str]}"""
    if plate_on == 'auto':
        # 注意の無い計画を優先し、その中で旋回の合計が小さい側を選ぶ(12/3: 向きはどちらでもよいとユーザー確認)
        cands = [plan_side_approach(cx, cy, axis_deg, side_distance, on, lead_in, along, plate_half_len, clearance,
                                    edge_to_plate, turn_radius) for on in ('right', 'left')]
        return min(cands, key=lambda p: (not p['ok'], abs(p['turn1_deg']) + abs(p['turn2_deg'])))
    a = math.radians(axis_deg)
    u = np.array([math.sin(a), math.cos(a)])            # 縦板の長手(axis_deg=0 で +y)
    c = np.array([cx, cy], float)
    n = np.array([-u[1], u[0]])                          # 縦板の法線
    if n @ (-c) < 0:                                     # 機体のいる側へ向ける
        n = -n
    # 最終の向き h: 鋼板が右に来る = 機体の左方向が法線 n(鋼板から機体へ)と同じ
    h = np.array([n[1], -n[0]]) if plate_on == 'right' else np.array([-n[1], n[0]])
    goal = c + n * side_distance + h * along
    entry = goal - h * lead_in
    t1 = math.atan2(entry[1], entry[0])
    d1 = float(np.hypot(*entry))
    th = math.atan2(h[1], h[0])
    t2 = math.remainder(th - t1, 2 * math.pi)
    p0, p1 = c - u * plate_half_len, c + u * plate_half_len
    clear1 = _seg_dist(np.zeros(2), entry, p0, p1)
    clear2 = _seg_dist(entry, goal, p0, p1)
    notes = []
    if clear1 < clearance:
        notes.append(f'進入点へ向かう直進が縦板に {clear1:.2f}m まで近づく(下限 {clearance:.2f}m)')
    if clear2 < min(clearance, side_distance) - 0.02:
        notes.append(f'最後の直進が縦板に {clear2:.2f}m まで近づく')
    if side_distance < BODY_HALF_WID + 0.10:
        notes.append('横の距離が小さすぎる(胴体の側面から縦板まで 10cm 未満)')
    if lead_in < 0.05 and side_distance - edge_to_plate < turn_radius + 0.05:
        notes.append(f'横付け位置でその場旋回する余裕が無い(中心から部材の縁まで {side_distance - edge_to_plate:.2f}m、'
                     f'回るのに {turn_radius + 0.05:.2f}m 要る)。lead_in を付けること')
    if d1 < 0.3:
        notes.append(f'進入点までが {d1:.2f}m と近い。この機体は短い直進が苦手(行き過ぎ約0.10m)')
    if abs(math.degrees(t2)) > 135:
        notes.append(f'2回目の旋回が {math.degrees(t2):+.0f}度と大きい(旋回の誤差が増える)')
    return {'turn1_deg': math.degrees(t1), 'drive1': d1, 'turn2_deg': math.degrees(t2), 'drive2': float(lead_in),
            'goal': (float(goal[0]), float(goal[1])), 'entry': (float(entry[0]), float(entry[1])),
            'heading_deg': math.degrees(th), 'clear1': clear1, 'clear2': clear2, 'ok': not notes, 'notes': notes,
            'plate_on': plate_on}


def _seg_dist(a0, a1, b0, b1, steps=40):
    """線分 a と線分 b のいちばん近い距離(刻んで求める。精度は 1cm 程度で足りる)。"""
    ta = np.linspace(0, 1, steps)[:, None]
    pa = a0 + (a1 - a0) * ta
    pb = b0 + (b1 - b0) * ta
    return float(np.min(np.hypot(pa[:, None, 0] - pb[None, :, 0], pa[:, None, 1] - pb[None, :, 1])))


def plan_text(p):
    """計画を1行で。"""
    s = (f"[鋼板は機体の{'右' if p['plate_on'] == 'right' else '左'}] 旋回 {p['turn1_deg']:+.0f}度 → 直進 {p['drive1']:.2f}m → 旋回 {p['turn2_deg']:+.0f}度"
         + (f" → 直進 {p['drive2']:.2f}m" if p['drive2'] > 0.01 else '') +
         f"  (縦板への最接近 {min(p['clear1'], p['clear2']):.2f}m)")
    return s + ('' if p['ok'] else '  [注意] ' + ' / '.join(p['notes']))
