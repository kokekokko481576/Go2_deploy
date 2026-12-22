"""ROS なしで判定を確かめる(#93)"""
import math

from go2d1_crossing.logic import (advance, after_takeover_ok, from_cross, next_gain, parse_kv, ready_ok,
                                  steady, to_cross)


def test_parse_kv():
    r = parse_kv('ready=0 confirmed=1 dist=1.2 yaw_deg=+2.5 y=+0.05 moving=0 age=0.0 why=yaw,odom')
    assert r['confirmed'] == '1' and r['why'] == 'yaw,odom' and r['dist'] == '1.2'


def test_ready_ok():
    assert ready_ok(parse_kv('ready=1 confirmed=1 moving=0 age=0.0 why=-'))
    assert not ready_ok(parse_kv('ready=1 confirmed=1 moving=1 age=0.0 why=-'))
    assert not ready_ok(parse_kv('ready=1 confirmed=1 moving=0 age=3.0 why=-'))
    assert not ready_ok(None)


def test_after_takeover_ok():
    # 12/8 実機:受け取ったあとは純正の odom が止まるので「odom」が理由に残る → 通す
    assert after_takeover_ok(parse_kv('ready=0 confirmed=1 yaw_deg=+2.0 age=0.0 why=odom'), 10.0)
    assert after_takeover_ok(parse_kv('ready=1 confirmed=1 yaw_deg=+2.0 age=0.0 why=-'), 10.0)
    assert after_takeover_ok(parse_kv('ready=0 confirmed=1 yaw_deg=+8.0 age=0.0 why=yaw,odom'), 10.0)
    # 通さない:確認済みでない・距離・左右・向き 10° 超え・表示が古い
    assert not after_takeover_ok(parse_kv('ready=0 confirmed=0 yaw_deg=+2.0 age=0.0 why=confirmed,odom'), 10.0)
    assert not after_takeover_ok(parse_kv('ready=0 confirmed=1 yaw_deg=+2.0 age=0.0 why=dist,odom'), 10.0)
    assert not after_takeover_ok(parse_kv('ready=0 confirmed=1 yaw_deg=+2.0 age=0.0 why=y,odom'), 10.0)
    assert not after_takeover_ok(parse_kv('ready=0 confirmed=1 yaw_deg=+12.0 age=0.0 why=yaw,odom'), 10.0)
    assert not after_takeover_ok(parse_kv('ready=0 confirmed=1 yaw_deg=+2.0 age=3.0 why=age,odom'), 10.0)


def test_steady():
    assert steady([2.0, 2.5, 3.0, 2.2, 2.8], 3.0)[0] == 2.5
    assert steady([2.0, 2.5, 3.0], 3.0)[0] is None             # 足りない
    assert steady([2.0, 7.0, 3.0, 2.2, 2.8], 3.0)[0] is None   # ぶれている


def test_cross_roundtrip():
    o = (1.0, 2.0, math.radians(30))
    p = from_cross(o, 0.3, -0.1, 0.05)
    c = to_cross(o, *p)
    assert all(abs(a - b) < 1e-9 for a, b in zip(c, (0.3, -0.1, 0.05)))


def test_advance():
    # 体の向き 90° のとき、odom で前へ 1 m(odom の座標では +x)→ 地図では +y へ odom_scale 倍
    p = advance((0.0, 0.0, math.pi / 2), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 1.15)
    assert abs(p[0]) < 1e-9 and abs(p[1] - 1.15) < 1e-9


def test_next_gain():
    want = math.radians(-6.0)
    assert abs(next_gain(1.0, want, math.radians(-3.0)) - 2.0) < 1e-9   # 半分しか回らない → 2 倍
    assert next_gain(1.0, want, math.radians(-9.0)) == 1.0              # 回りすぎは 1 倍のまま
    assert next_gain(1.0, want, math.radians(0.1)) == 1.0               # ほとんど回らない
    assert next_gain(2.5, want, math.radians(-1.0)) == 3.0              # 3 倍まで
