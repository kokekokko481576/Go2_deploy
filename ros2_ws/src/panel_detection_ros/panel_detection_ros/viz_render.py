"""検知 → 接近 → 横付けの処理を1枚の画面に描く。**ROSに依存しない**(記録の再生と、実機のライブ表示で共用)。2026-12-08

画面(1280x720):
  左上  カメラ画像と検出枠(信頼度・方位・距離)
  右上  上から見た図(機体が基準、前が上)。LiDAR の点、検出した鋼板(縦板)、停止位置、速度指令の向き、通った跡
  下    段階(検知 → 接近 → 正面で停止 → 横付け → 完了)と、検知の値・制御の状態・速度指令

render(state) に渡す state(dict。無い項目は描かない):
  image      : カメラ画像(BGR)             image_note : 画像の左下に出す注記
  target     : 検出ノードの target(conf, box, bearing, dist, src) か None
  cloud      : 点群 Nx3(base_link)          floor : 床の平面 (a, b, c)
  plate      : 縦板 {'x','y','axis_deg'}(機体が基準)
  goal       : 停止位置 (x, y)(機体が基準)  goal_label : その名前
  trail      : 通った跡 [(x, y), ...](機体が基準)
  phase      : 0=検知待ち 1=接近 2=正面で停止 3=横付け 4=完了
  ctrl_state : 制御の状態(文字)            vx, wz : 速度指令
  plan_text  : 横付けの計画(文字)          t : 開始からの秒
"""
import math

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from panel_detection_ros.panel_core import floor_z_at
from panel_detection_ros.plate_pose import CLOUD_X_SHIFT

W, H = 1280, 720
CAM_W, CAM_H = 800, 450
MAP_W, MAP_H = W - CAM_W, CAM_H
SCALE = 125.0                       # 上から見た図: 1m あたりの画素
MAP_ORG = (MAP_W // 2, MAP_H - 60)  # 機体中心の位置(図の中)
FONT_PATH = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
PHASES = ['検知', '接近(旋回 → 直進)', '正面で停止', '横付け(旋回 → 直進 → 旋回)', '完了']
SRC_NAME = {'lidar': 'LiDAR', 'image': '画像から推定', 'ground': '床面の仮定', 'none': '—'}

BG = (30, 26, 24)
C_TEXT = (235, 235, 235)
C_DIM = (150, 150, 150)
C_DET = (90, 220, 90)        # 検出(緑)
C_GOAL = (60, 180, 255)      # 停止位置(橙)
C_PTS = (255, 200, 120)      # 床より高い点(水色)
C_FLOOR = (90, 84, 80)
C_ROBOT = (240, 240, 240)
C_CMD = (80, 80, 255)        # 速度指令(赤)

_fonts = {}


def _font(size):
    if size not in _fonts:
        _fonts[size] = ImageFont.truetype(FONT_PATH, size)
    return _fonts[size]


def _m2p(x, y):
    """機体が基準の位置[m] → 上から見た図の画素(前が上、左が左)。"""
    return int(round(MAP_ORG[0] - y * SCALE)), int(round(MAP_ORG[1] - x * SCALE))


def _draw_map(st):
    m = np.full((MAP_H, MAP_W, 3), BG, np.uint8)
    for r in (1.0, 2.0, 3.0):                                  # 距離の目安
        cv2.circle(m, _m2p(0, 0), int(r * SCALE), (60, 56, 54), 1, cv2.LINE_AA)
    cloud = st.get('cloud')
    if cloud is not None and len(cloud):
        x, y = cloud[:, 0] - CLOUD_X_SHIFT, cloud[:, 1]
        px = np.round(MAP_ORG[0] - y * SCALE).astype(int)
        py = np.round(MAP_ORG[1] - x * SCALE).astype(int)
        ok = (px >= 0) & (px < MAP_W) & (py >= 0) & (py < MAP_H)
        hi = np.zeros(len(cloud), bool)
        if st.get('floor') is not None:
            hz = cloud[:, 2] - floor_z_at(st['floor'], cloud[:, 0], cloud[:, 1])
            hi = (hz >= 0.06) & (hz <= 0.8)
        m[py[ok & ~hi], px[ok & ~hi]] = C_FLOOR
        for u, v in zip(px[ok & hi], py[ok & hi]):
            cv2.circle(m, (int(u), int(v)), 1, C_PTS, -1)
    trail = st.get('trail') or []
    for a, b in zip(trail[:-1], trail[1:]):
        cv2.line(m, _m2p(*a), _m2p(*b), (170, 170, 170), 1, cv2.LINE_AA)
    pl = st.get('plate')
    if pl is not None:
        a = math.radians(pl['axis_deg'])
        u = np.array([math.sin(a), math.cos(a)]) * 0.19        # 縦板の長さ 約0.37m
        c = np.array([pl['x'], pl['y']])
        cv2.line(m, _m2p(*(c - u)), _m2p(*(c + u)), C_DET, 4, cv2.LINE_AA)
    tg = st.get('target')
    if tg is not None and tg.get('dist') is not None:           # カメラ(中心の0.333m前)から検出への視線
        b, d = tg['bearing'], tg['dist']
        q = _m2p(0.333 + d * math.cos(b), d * math.sin(b))
        cv2.line(m, _m2p(0.333, 0), q, (60, 130, 60), 1, cv2.LINE_AA)
        if pl is None:
            cv2.circle(m, q, 6, C_DET, -1, cv2.LINE_AA)
    g = st.get('goal')
    if g is not None:
        p = _m2p(*g)
        cv2.circle(m, p, 9, C_GOAL, 2, cv2.LINE_AA)
        cv2.line(m, (p[0] - 13, p[1]), (p[0] + 13, p[1]), C_GOAL, 1, cv2.LINE_AA)
        cv2.line(m, (p[0], p[1] - 13), (p[0], p[1] + 13), C_GOAL, 1, cv2.LINE_AA)
    cv2.rectangle(m, (0, 0), (MAP_W, 128), BG, -1)             # 見出しと凡例の下地
    # 機体(胴体 0.70 x 0.31m)と、速度指令の向き
    cv2.rectangle(m, _m2p(0.35, 0.155), _m2p(-0.35, -0.155), BG, -1)
    cv2.rectangle(m, _m2p(0.35, 0.155), _m2p(-0.35, -0.155), C_ROBOT, 2, cv2.LINE_AA)
    cv2.fillPoly(m, [np.array([_m2p(0.35, 0.10), _m2p(0.35, -0.10), _m2p(0.47, 0)])], C_ROBOT)
    vx, wz = st.get('vx') or 0.0, st.get('wz') or 0.0
    if abs(vx) > 0.01:
        cv2.arrowedLine(m, _m2p(0.5, 0), _m2p(0.5 + vx * 1.6, 0), C_CMD, 3, cv2.LINE_AA, tipLength=0.3)
    if abs(wz) > 0.01:
        s = 1 if wz > 0 else -1
        cv2.ellipse(m, _m2p(0, 0), (48, 48), 0, -90 - s * 70 if s > 0 else -90, -90 if s > 0 else -90 + 70, C_CMD, 3, cv2.LINE_AA)
        e = math.radians(70) * s
        tip = (MAP_ORG[0] - int(48 * math.sin(e)), MAP_ORG[1] - int(48 * math.cos(e)))
        cv2.circle(m, tip, 6, C_CMD, -1, cv2.LINE_AA)
    return m


def _draw_cam(st):
    img = st.get('image')
    if img is None:
        return np.full((CAM_H, CAM_W, 3), (20, 20, 20), np.uint8)
    v = img.copy()
    tg = st.get('target')
    if tg is not None and st.get('show_box', True):
        x1, y1, x2, y2 = tg['box']
        cv2.rectangle(v, (x1, y1), (x2, y2), C_DET, 4)
    return cv2.resize(v, (CAM_W, CAM_H), interpolation=cv2.INTER_AREA)


def render(st):
    """state → 画面(BGR, 720x1280)。"""
    frame = np.full((H, W, 3), BG, np.uint8)
    frame[:CAM_H, :CAM_W] = _draw_cam(st)
    frame[:MAP_H, CAM_W:] = _draw_map(st)
    cv2.line(frame, (CAM_W, 0), (CAM_W, CAM_H), (70, 66, 64), 1)
    cv2.line(frame, (0, CAM_H), (W, CAM_H), (70, 66, 64), 1)

    # 段階の帯
    phase = st.get('phase', 0)
    x = 20
    chips = []
    for i, name in enumerate(PHASES):
        w = 40 + _font(22).getlength(name)
        col = (70, 160, 70) if i == phase else ((70, 66, 64) if i > phase else (60, 90, 60))
        cv2.rectangle(frame, (int(x), CAM_H + 16), (int(x + w), CAM_H + 58), col, -1)
        chips.append((x + 20, CAM_H + 22, name, C_TEXT if i <= phase else C_DIM))
        x += w + 14

    pil = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    d = ImageDraw.Draw(pil)
    rgb = lambda c: (c[2], c[1], c[0])
    for cx, cy, name, col in chips:
        d.text((cx, cy), name, font=_font(22), fill=rgb(col))
    d.text((12, 8), 'Go2 前方カメラ + 部材の検出(YOLO)', font=_font(20), fill=rgb(C_TEXT), stroke_width=2, stroke_fill=(0, 0, 0))
    if st.get('image_note'):
        d.text((12, CAM_H - 30), st['image_note'], font=_font(16), fill=rgb(C_DIM), stroke_width=2, stroke_fill=(0, 0, 0))
    d.text((CAM_W + 12, 8), '上から見た図(LiDAR の点と計画)', font=_font(20), fill=rgb(C_TEXT))
    lg = [(C_PTS, '床より高い点'), (C_DET, '検出した部材(縦板)'), (C_GOAL, st.get('goal_label') or '停止位置'), (C_CMD, '速度指令')]
    for i, (c, name) in enumerate(lg):
        d.rectangle((CAM_W + 14, 42 + i * 22, CAM_W + 26, 54 + i * 22), fill=rgb(c))
        d.text((CAM_W + 34, 36 + i * 22), name, font=_font(15), fill=rgb(C_DIM))
    for r in (1.0, 2.0, 3.0):
        p = _m2p(r, 0)
        d.text((CAM_W + p[0] + 4, p[1] + 2), f'{r:.0f}m', font=_font(13), fill=rgb(C_DIM))

    tg = st.get('target')
    if tg is not None and st.get('show_box', True):
        sx, sy = CAM_W / 1280.0, CAM_H / 720.0
        txt = f"部材 {tg['conf']:.2f}"
        d.text((tg['box'][0] * sx, max(34, tg['box'][1] * sy - 28)), txt, font=_font(20), fill=rgb(C_DET), stroke_width=2, stroke_fill=(0, 0, 0))

    # 下段: 検知 / 制御 / 計画
    y0 = CAM_H + 78
    d.text((20, y0), '検知(カメラ + LiDAR)', font=_font(18), fill=rgb(C_DIM))
    if tg is None:
        d.text((20, y0 + 30), '部材は見えていない', font=_font(26), fill=rgb(C_DIM))
    else:
        d.text((20, y0 + 30), f"信頼度 {tg['conf']:.2f}   方位 {math.degrees(tg['bearing']):+.0f}度", font=_font(26), fill=rgb(C_DET))
        if tg.get('dist') is not None:
            d.text((20, y0 + 70), f"距離 {tg['dist']:.2f} m", font=_font(34), fill=rgb(C_DET))
            d.text((250, y0 + 84), f"出どころ: {SRC_NAME.get(tg.get('src'), tg.get('src'))}", font=_font(18), fill=rgb(C_DIM))
        else:
            d.text((20, y0 + 70), '距離 —', font=_font(34), fill=rgb(C_DIM))
    d.text((470, y0), '制御(検出結果から速度指令を計算)', font=_font(18), fill=rgb(C_DIM))
    d.text((470, y0 + 30), st.get('ctrl_state') or '待機', font=_font(26), fill=rgb(C_TEXT))
    vx, wz = st.get('vx') or 0.0, st.get('wz') or 0.0
    moving = abs(vx) > 0.01 or abs(wz) > 0.01
    d.text((470, y0 + 70), f'前進 {vx:.2f} m/s', font=_font(30), fill=rgb(C_CMD if abs(vx) > 0.01 else C_DIM))
    d.text((470, y0 + 110), f"旋回 {wz:+.2f} rad/s{'(左)' if wz > 0.01 else '(右)' if wz < -0.01 else ''}", font=_font(30),
           fill=rgb(C_CMD if abs(wz) > 0.01 else C_DIM))
    d.text((880, y0), '計画', font=_font(18), fill=rgb(C_DIM))
    for i, line in enumerate((st.get('plan_text') or '').split('\n')[:5]):
        d.text((880, y0 + 30 + i * 30), line, font=_font(20), fill=rgb(C_TEXT))
    if st.get('t') is not None:
        d.text((W - 110, H - 34), f"{st['t']:5.1f} 秒", font=_font(20), fill=rgb(C_DIM))
    if st.get('footer'):
        d.text((20, H - 34), st['footer'], font=_font(16), fill=rgb(C_DIM))
    return cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)
