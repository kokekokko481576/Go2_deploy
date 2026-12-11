"""跨ぎのアクションの判定のうち、ROS を使わない部分(#93)。テストから直接呼べるように分けてある。

中身は planner の台本(sim/go2d1/realrobot/go2d1_course の conductor_ros.py、12/8 の実機で通った版)と同じ決まり。
"""
import math

# cross の座標で、跨ぐ板の手前の面の x(原点は板の手前の面から 0.75 m 手前)
FRONT_X = 0.75


def parse_kv(s):
    """「ready=1 dist=0.9 why=…」→ dict(why は最後まで)。cross_ready・status の形"""
    d = {}
    rest = s.strip()
    if 'why=' in rest:
        rest, why = rest.split('why=', 1)
        d['why'] = why.strip()
    for tok in rest.split():
        if '=' in tok:
            k, v = tok.split('=', 1)
            d[k] = v
    return d


def fnum(d, k, default=None):
    try:
        return float(d[k])
    except (KeyError, ValueError, TypeError):
        return default


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def to_cross(o, x, y, yaw):
    """地図(map)の位置 → cross の位置。o = cross の原点と向き(map)"""
    ox, oy, oyaw = o
    dx, dy = x - ox, y - oy
    c, s = math.cos(oyaw), math.sin(oyaw)
    return c * dx + s * dy, -s * dx + c * dy, wrap(yaw - oyaw)


def from_cross(o, cx, cy, cyaw):
    """cross の位置 → 地図(map)の位置"""
    c, s = math.cos(o[2]), math.sin(o[2])
    return o[0] + c * cx - s * cy, o[1] + s * cx + c * cy, wrap(o[2] + cyaw)


def advance(pose0, odom0, odom1, odom_scale):
    """pose0(map、odom0 を受けたときの位置)を、odom0 → odom1 の動きで進める。odom = (x, y, yaw)。
    純正の odom は実際より短い(実機で 7〜18%、12/7)ので odom_scale を掛ける"""
    dx, dy = odom1[0] - odom0[0], odom1[1] - odom0[1]
    c, s = math.cos(-odom0[2]), math.sin(-odom0[2])
    fx, fy = (c * dx - s * dy) * odom_scale, (s * dx + c * dy) * odom_scale
    c, s = math.cos(pose0[2]), math.sin(pose0[2])
    return pose0[0] + c * fx - s * fy, pose0[1] + s * fx + c * fy, wrap(pose0[2] + wrap(odom1[2] - odom0[2]))


def ready_ok(r):
    """受け渡す前の合図:ノードの ready=1・止まっている・表示が新しい"""
    return (r is not None and r.get('ready') == '1' and r.get('moving') == '0'
            and fnum(r, 'age', 99.0) <= 1.0)


def after_takeover_ok(r, yaw_max_deg):
    """受け取ったあとの合図。純正の odom は takeover で止まる(12/8 実機)ので、ノードの理由の
    odom・hold と、odom から出す moving は見ない。残す条件:確認済み・距離・左右・向き yaw_max まで・表示が新しい"""
    if r is None or r.get('confirmed') != '1' or fnum(r, 'age', 99.0) > 1.0:
        return False
    why = set(filter(None, r.get('why', '').split(','))) - {'odom', 'hold', '-'}   # 「-」は理由なし
    yd = fnum(r, 'yaw_deg')
    if 'yaw' in why and yd is not None and abs(yd) <= yaw_max_deg:
        why.discard('yaw')
    return not why


def steady(values, spread_max_deg, min_n=5):
    """止まってから届いた確認済みの向き(°)の中央値。足りない・ぶれていれば (None, 理由)。
    LiDAR の向きは 1 回ごとに 4〜5° ぶれ、10° 超えも出る(12/7 実機)ので、1 つの値では決めない"""
    v = [y for y in values if y is not None and not math.isnan(y)]
    if len(v) < min_n:
        return None, f'確認済みの向きが {len(v)} 個しか届かない'
    spread = max(v) - min(v)
    if spread > spread_max_deg:
        return None, f'確認済みの向きがぶれている({min(v):+.1f}〜{max(v):+.1f}°)'
    v = sorted(v)
    return v[len(v) // 2], None


def next_gain(gain, want, done):
    """回り足りなかった分だけ次は多めに(1〜3 倍)。止めた所から胴体のねじれが戻り、
    回った量が指令の半分ほどになることがある(12/8 Gazebo)"""
    if abs(done) < math.radians(0.5) or done * want <= 0:
        return gain
    return max(1.0, min(3.0, gain * abs(want) / abs(done)))
