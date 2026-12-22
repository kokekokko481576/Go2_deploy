"""防撓パネル(鋼板)検出ノード。**マーカー検出ノード(marker_detector_node)と同じ形式で目標を出す**ので、
既存の接近制御(marker_approach)にトピックの付け替えだけでつながる。機体には何も送らない。

  前方カメラ(H264マルチキャスト) -> 歪み補正 -> YOLOv8n(ONNX, CPU) -> 方位角 + 距離 -> 目標位置

| 種別 | 名前 | 型 | 内容 |
|---|---|---|---|
| 配信 | ~/pose | geometry_msgs/PoseStamped | 目標(検出枠の下辺中点=板の手前の縁)。frame_id は go2_front_camera。**検出中だけ出す** |
| 配信 | ~/diagnostics | diagnostic_msgs/DiagnosticArray | 毎フレーム出す。status名は marker_detector(接近制御がこの名前で読むため) |
| 配信 | ~/guidance | std_msgs/String | NaVILA形式の中位行動(turn left 30 degree など)。検出中だけ |
| 配信 | ~/detections | std_msgs/String | 全検出のJSON(信頼度・枠・方位角・距離) |
| 配信 | ~/image/compressed | sensor_msgs/CompressedImage | 検出枠を描いた画像(JPEG) |
| 配信 | ~/image_raw/compressed | sensor_msgs/CompressedImage | 枠なしの補正済み画像(幅640)。購読者がいるときだけ |
| 購読 | cloud(既定 /utlidar/cloud_base) | sensor_msgs/PointCloud2 | base_link座標の点群。距離とカメラ高さの推定に使う |

姿勢(向き)は「板の面がカメラの方を向いている」ことにして出す。**板の本当の向きは分からない**ので、
接近制御は必ず `use_normal:=false`(視線上の standoff 点へ寄る)で使うこと。ambiguity は常に 0 を出し、
接近制御が法線を採用しないようにしてある。

距離の出し方(distance_source):
  ground : 床面仮定(枠の下辺を床の点とみなす)。枠が画面下端で切れると使えない
  lidar  : 枠の方位の範囲の、床より少し高いLiDAR点
  auto   : LiDAR が取れれば lidar、取れなければ ground(枠が下端で切れていれば出さない)
どちらの値も diagnostics に出る(dist_ground / dist_lidar)。**2つは基準が違う**: ground は板の手前の縁、
lidar は縦板(防撓材)まで。途中で切り替わると目標が数十cm動くので、接近中は lidar が出続ける範囲で使うこと。

2026-11-30 の実測(伏せ、鋼板は正面、巻尺はレンズから): 縦板まで 0.95m に対し lidar 1.04m(+9cm)。
手前の縁まで 0.80m に対し ground 0.55〜0.57m(-24cm)。**床面仮定は粗い**: カメラが低い(伏せ0.18m・立位0.33m)ので
俯角1度の誤差が 0.8m先で7cm、2m先で数十cmになり、検出枠の下辺も板の縁より下に余白がある。

カメラ高さ(camera_height): 0以下なら LiDAR の床の高さから毎回求める(立ち・伏せで変わるため)。
点群が来ないときは camera_height_fallback を使う。

映像の受信は GStreamer(gi)を直接使う。**cv2 の GStreamer 対応に依らない**(~/.local の opencv 5.0 は非対応)。
source を `dir:<フォルダ>` にすると、フォルダの画像を順に流す(機体なしの試験用。歪み補正済みの画像を置く)。
"""
import glob
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, PointCloud2
from std_msgs.msg import String

from panel_detection_ros.panel_core import (Geometry, OnnxPanelDetector, TargetFilter, fit_floor,
                                            guidance_text, lidar_range)
from panel_detection_ros.plate_pose import plate_front


class GstCamera:
    """Go2前方カメラ(230.1.1.1:1720 のH264/RTP)を受信し、最新の1枚(BGR)だけを持つ。"""

    def __init__(self, iface):
        import gi
        gi.require_version('Gst', '1.0')
        from gi.repository import Gst
        Gst.init(None)
        self.Gst = Gst
        self.pipe = Gst.parse_launch(
            f'udpsrc address=230.1.1.1 port=1720 multicast-iface={iface} '
            '! application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! h264parse ! queue '
            '! avdec_h264 ! videoconvert ! video/x-raw,format=BGR '
            '! appsink name=sink sync=false drop=true max-buffers=1')
        self.sink = self.pipe.get_by_name('sink')
        self.pipe.set_state(Gst.State.PLAYING)
        self.frame, self.t, self.stop = None, None, False
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def _loop(self):
        Gst = self.Gst
        while not self.stop:
            s = self.sink.emit('try-pull-sample', 200 * Gst.MSECOND)
            if s is None:
                continue
            st = s.get_caps().get_structure(0)
            w, h = st.get_value('width'), st.get_value('height')
            buf = s.get_buffer()
            ok, info = buf.map(Gst.MapFlags.READ)
            if not ok:
                continue
            try:
                a = np.frombuffer(info.data, np.uint8)
                stride = len(a) // h
                self.frame = a.reshape(h, stride)[:, :w * 3].reshape(h, w, 3).copy()
                self.t = time.time()
            finally:
                buf.unmap(info)

    def read(self):
        return self.frame, self.t

    def close(self):
        self.stop = True
        self.th.join(timeout=1.0)
        self.pipe.set_state(self.Gst.State.NULL)


class DirCamera:
    """フォルダの画像を順に流す(試験用)。"""

    def __init__(self, path, period):
        self.files = sorted(glob.glob(os.path.join(os.path.expanduser(path), '*.jpg'))
                            + glob.glob(os.path.join(os.path.expanduser(path), '*.png')))
        if not self.files:
            raise SystemExit(f'画像がありません: {path}')
        self.period, self.t0 = period, time.time()

    def read(self):
        i = int((time.time() - self.t0) / self.period) % len(self.files)
        return cv2.imread(self.files[i]), time.time()

    def close(self):
        pass


def quat_facing(bearing):
    """z軸(面の法線)が、目標からカメラへ向く水平ベクトルになる姿勢のクォータニオン(x, y, z, w)。"""
    zx, zy, zz = -math.cos(bearing), -math.sin(bearing), 0.0
    xx, xy, xz = 0.0, 0.0, 1.0                     # x軸 = 上
    yx, yy, yz = zy * xz - zz * xy, zz * xx - zx * xz, zx * xy - zy * xx  # y = z × x
    m = [[xx, yx, zx], [xy, yy, zy], [xz, yz, zz]]
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    i = max(range(3), key=lambda k: m[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + m[i][i] - m[j][j] - m[k][k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (m[j][i] + m[i][j]) / s
    q[k] = (m[k][i] + m[i][k]) / s
    q[3] = (m[k][j] - m[j][k]) / s
    return tuple(q)


class PanelDetectorNode(Node):

    def __init__(self):
        super().__init__('panel_detector_node')
        d = self.declare_parameter
        d('source', 'go2')                 # go2 | dir:<フォルダ>
        d('iface', 'enp2s0')
        d('model', '')                     # 空ならパッケージ同梱の panel_v5_1130.onnx
        d('conf', 0.4)
        d('iou', 0.5)
        d('calib', os.path.expanduser('~/marker_detection/calib/camera_go2_front.yaml'))
        d('undistort', True)               # dir: のときは補正済みの画像を置き、false にする
        d('rate', 10.0)
        d('confirm_need', 3)
        d('confirm_window', 5)
        d('distance_source', 'auto')       # auto | ground | lidar
        d('cloud_topic', '/utlidar/cloud_base')
        d('cloud_window', 1.0)             # 点群を貯める時間[s]
        # base_link -> カメラ(2026-09-23 実測。marker_approach と同じ値)
        d('camera_x', 0.333)
        d('camera_y', 0.0)
        d('camera_z', 0.035)
        d('camera_pitch_deg', 0.0)         # 下向きが正
        d('camera_height', -1.0)           # 床->レンズ[m]。0以下なら LiDAR の床から求める
        d('camera_height_fallback', 0.33)  # 点群が無いときの値(立位の概算。**未実測**)
        # LiDAR の距離は巻尺より長く出る(原因未特定)。姿勢ごとの実測の差を引いて補正する。
        #   立位(カメラ高さ0.28m以上): 巻尺0.73/0.80/0.92m に対し +0.20/+0.22/+0.19m (11/30〜12/1、3点)
        #   伏せ: 巻尺0.95m に対し +0.09m (11/30、1点)
        # 補正前の値は diagnostics の dist_lidar_raw に出る。0 にすると補正しない
        # **2026-12-04 訂正**: 上の巻尺の値は、縦板ではなく「鋼板の手前の縁」(縦板より0.14m手前)までを測ったものだった
        # (12/1・12/3 の立位の距離確認と、走行後の停止位置のすべて。ユーザー確認。11/30 の立位2点も同じ差なので同様とみられる)。したがって
        #   ・補正後の距離(dist_lidar / distance)は、実際には「レンズから鋼板の手前の縁まで」に合わせてある
        #   ・縦板そのものに対する LiDAR の差は 立位で約0.06m(0.20 - 0.14)、伏せは 11/30 に縦板0.95mで+0.09m(これは縦板基準)
        #   ・接近の standoff も「手前の縁」基準で効いている(standoff 1.20 = レンズから縁まで0.87m狙い、縦板までは約1.01m)
        # 動作は変えていない(値を変えると止まる位置が0.14mずれる)。縦板基準に直すなら、巻尺を縦板に当てて測り直してから
        d('lidar_bias_stand', 0.20)
        d('lidar_bias_lie', 0.09)
        # 立位のときの「画像だけからの距離」(検出枠の下辺の行から。12/1 の実測で合わせた経験式)。
        #   距離[m] = img_k / (下辺の行 - img_c)。巻尺1.08mで行684、1.58mで行602 に合わせた。
        #   下辺が img_sat_row より下(画面下端近く)は、板の手前の縁が画面から出かかっていて使えない(0.9m以内としか言えない)
        # LiDAR の距離は、枠の方位にある別の物(箱・台車など)を拾うことがあるので、この値と突き合わせて採否を決める:
        # 差が img_tol 以内なら LiDAR、外れたらこの値を使う。12/1 の斜め出発で、LiDAR が実際より約0.6m短く出て
        # (鋼板のそばの物を拾ったとみられる)、途中で正しい値に切り替わり、距離が0.5m飛んだ
        d('img_k', 280.0)
        d('img_c', 425.0)
        d('img_sat_row', 690.0)
        d('img_tol', 0.30)
        # 12/3 追加。歩行中の距離の読みの遅れを減らすための設定と、遠い鋼板で奥の物を拾う件の対策
        #   cloud_recent: まず直近この秒数の点群だけで縦板を探し、見つからなければ cloud_window ぶん全部で探す。
        #       貯めた点群は機体が動いた分だけ古い(0.5秒ぶんの中央は約0.25秒前=0.35m/sで約9cm)。0 で無効
        #   smooth_n: 最終の距離をならす個数(中央値)。5個だと約0.2秒、3個だと約0.1秒遅れる
        #   far_lo_ratio: LiDAR で探す範囲の手前側を「画像の距離×この比」まで広げる(遠いときだけ効く)。
        #       歩き出した後は機首が上がって検出枠が上へずれ、画像の距離が2m超で0.3〜0.9m長く出る。
        #       そのとき鋼板(2.1〜2.4m)が範囲の手前へ外れ、奥の段ボール・棚(3.0m)が選ばれた(12/3 の3本)
        d('cloud_recent', 0.25)
        d('smooth_n', 3)
        d('far_lo_ratio', 0.65)
        d('save_cloud', False)             # true: save_period ごとの画像と一緒に点群(時刻つき)も保存する(後からの検証用)
        d('standoff', 0.65)                # guidance の「止まる」判定用(カメラ->板の手前の縁)[m]
        d('publish_image', True)
        d('save_dir', '')                  # 指定すると、学習素材として補正済みの画像を save_period 秒ごとに保存
        d('save_period', 1.0)
        g = lambda n: self.get_parameter(n).value

        model = g('model') or self._bundled_model()
        self.det = OnnxPanelDetector(model, conf=g('conf'), iou=g('iou'))
        self.filter = TargetFilter(g('confirm_need'), g('confirm_window'))
        self.cam_xyz = (g('camera_x'), g('camera_y'), g('camera_z'))
        self.pitch = math.radians(g('camera_pitch_deg'))
        self.cam_h_param, self.cam_h_fallback = g('camera_height'), g('camera_height_fallback')
        self.dist_src, self.standoff = g('distance_source'), g('standoff')
        self.bias_stand, self.bias_lie = g('lidar_bias_stand'), g('lidar_bias_lie')
        self.img_k, self.img_c, self.img_sat, self.img_tol = g('img_k'), g('img_c'), g('img_sat_row'), g('img_tol')
        self.cloud_recent, self.smooth_n, self.far_lo_ratio = g('cloud_recent'), max(1, int(g('smooth_n'))), g('far_lo_ratio')
        self.save_cloud = g('save_cloud')
        self.standing = False
        self.frame_log = None
        self.publish_image, self.save_dir, self.save_period = g('publish_image'), os.path.expanduser(g('save_dir')), g('save_period')
        self.cloud_window = g('cloud_window')
        self.undistort, self.calib = g('undistort'), g('calib')
        self.maps, self.geom = None, None
        self.clouds = []                   # [(時刻, 点群 Nx3)]
        self.last_save = 0.0
        self.n_frames, self.t_rate = 0, time.time()
        self.fps = 0.0
        self.last_frame_t = None
        self.floor_mem = None              # (時刻, 床の平面)。立位で当てはめが途切れることがあるので数秒は持ち越す
        self.snap_req = None               # スナップショットの名前(要求があったとき)

        src = g('source')
        period = 1.0 / g('rate')
        self.cam = DirCamera(src[4:], period) if src.startswith('dir:') else GstCamera(g('iface'))
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)

        self.pose_pub = self.create_publisher(PoseStamped, '~/pose', 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, '~/diagnostics', 10)
        self.guide_pub = self.create_publisher(String, '~/guidance', 10)
        self.dets_pub = self.create_publisher(String, '~/detections', 10)
        self.img_pub = self.create_publisher(CompressedImage, '~/image/compressed', 2)
        # 追っている鋼板の縦板の位置と向き(base_link、直近2秒の中央値)。横付けの計画(panel_side_plan)が使う。12/3
        self.plate_pub = self.create_publisher(String, '~/plate', 10)
        self.plate_hist = []
        # 枠を描いていない補正済みの画像(幅640)。NaVILA用データの記録(navila_logger_node)が使う
        self.raw_pub = self.create_publisher(CompressedImage, '~/image_raw/compressed', 2)
        # 点群の受信は、画像処理のタイマーとは別のグループ(別スレッド)で回す。
        # 12/1: 1つのスレッドで回していたとき、画像処理が1周期(0.1秒)に収まらない時間帯は、点群の受信が
        # 10〜20秒まるごと処理されなかった(タイマーが常に先に選ばれるため)。「点群が途切れる」の正体はこれ
        self.cloud_group = MutuallyExclusiveCallbackGroup()
        self.tick_group = MutuallyExclusiveCallbackGroup()
        self.cloud_lock = threading.Lock()
        self.create_subscription(PointCloud2, g('cloud_topic'), self.on_cloud, qos_profile_sensor_data,
                                 callback_group=self.cloud_group)
        # ~/snapshot に名前を送ると、そのときの画像・点群・検出結果を save_dir/snapshots に保存する(距離の調整用)
        self.create_subscription(String, '~/snapshot', lambda m: setattr(self, 'snap_req', m.data or 'snap'), 5)
        self.create_timer(period, self.tick, callback_group=self.tick_group)
        self.tick_ms = 0.0
        self.get_logger().info(f'パネル検出ノード 準備完了 model={os.path.basename(model)} conf>={g("conf")} '
                               f'source={src} 距離={self.dist_src}  (機体には何も送りません)')

    def _bundled_model(self):
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('panel_detection_ros'), 'models', 'panel_v5_1130.onnx')

    def _setup_geometry(self, w, h):
        fs = cv2.FileStorage(self.calib, cv2.FILE_STORAGE_READ)
        K, D = fs.getNode('camera_matrix').mat(), fs.getNode('distortion_coefficients').mat()
        cw, ch = int(fs.getNode('image_width').real()), int(fs.getNode('image_height').real())
        fs.release()
        if (cw, ch) != (w, h):
            raise SystemExit(f'映像の解像度 {w}x{h} が較正時 {cw}x{ch} と違います')
        # 学習画像(09_grab_go2_real_fpv.py の undistorted)と同じ補正: alpha=0
        newK, _ = cv2.getOptimalNewCameraMatrix(K, D, (w, h), 0)
        if self.undistort:
            self.maps = cv2.initUndistortRectifyMap(K, D, None, newK, (w, h), cv2.CV_16SC2)
        self.geom = Geometry(newK[0, 0], newK[1, 1], newK[0, 2], newK[1, 2], w, h, self.pitch)

    def on_cloud(self, msg):
        from sensor_msgs_py import point_cloud2 as pc2
        r = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = np.stack([r['x'], r['y'], r['z']], 1).astype(np.float32)
        now = time.time()
        with self.cloud_lock:
            self.clouds.append((now, pts))
            self.clouds = [c for c in self.clouds if now - c[0] <= self.cloud_window]

    def tick(self):
        t_tick = time.time()
        frame, t = self.cam.read()
        diag = DiagnosticArray()
        diag.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus(name='marker_detector', hardware_id='go2_front_camera')
        kv = {}
        if frame is None or (t is not None and time.time() - t > 1.0):
            st.level, st.message = DiagnosticStatus.ERROR, '映像が来ていません'
            kv['detected'] = 'false'
            self._finish(diag, st, kv)
            return
        if t == self.last_frame_t:          # 同じフレームを二度処理しない
            return
        self.last_frame_t = t
        if self.geom is None:
            self._setup_geometry(frame.shape[1], frame.shape[0])
        if self.maps is not None:
            frame = cv2.remap(frame, self.maps[0], self.maps[1], cv2.INTER_LINEAR)
        H, W = frame.shape[:2]

        t0 = time.time()
        dets = self.det.detect(frame)
        infer_ms = (time.time() - t0) * 1000
        self.n_frames += 1
        if time.time() - self.t_rate >= 2.0:
            self.fps = self.n_frames / (time.time() - self.t_rate)
            self.n_frames, self.t_rate = 0, time.time()

        now = time.time()
        with self.cloud_lock:
            clouds = list(self.clouds)
        pts = np.concatenate([c[1] for c in clouds]) if clouds and now - clouds[-1][0] < 1.0 else None
        recent = [c[1] for c in clouds if now - c[0] <= self.cloud_recent] if self.cloud_recent > 0 else []
        self.pts_recent = np.concatenate(recent) if recent and pts is not None else None
        floor = fit_floor(pts)
        n_front = 0 if pts is None else int(((pts[:, 0] > 0.3) & (pts[:, 0] < 2.0) & (np.abs(pts[:, 1]) < 1.0)).sum())
        if floor is not None:
            self.floor_mem = (now, floor)
        elif self.floor_mem is not None and now - self.floor_mem[0] < 3.0:
            floor = self.floor_mem[1]
        floor_z = None if floor is None else floor[2] + floor[0] * self.cam_xyz[0]   # カメラ直下の床
        if self.cam_h_param > 0:
            cam_h, h_src = self.cam_h_param, 'param'
        elif floor_z is not None:
            cam_h, h_src = self.cam_xyz[2] - floor_z, 'lidar'
        else:
            cam_h, h_src = self.cam_h_fallback, 'fallback'
        # 機体の前後の傾きを床の平面から補正する。床が前方へ下がって見える(a<0)=機首が上がっている
        # =カメラは取り付け角より上を向いている。補正しないと、伏せ(約2度の機首上げ)で距離が1〜2割短く出る
        tilt = math.atan(floor[0]) if floor is not None else 0.0
        self.geom.pitch = self.pitch + tilt

        self.standing = cam_h >= 0.28
        self.lidar_bias = self.bias_stand if self.standing else self.bias_lie
        infos = [self._measure(dt, W, H, cam_h, pts, floor) for dt in dets]
        tgt = self.filter.update(dets, W)
        ti = infos[dets.index(tgt)] if tgt is not None else None
        # 追っている対象のLiDAR距離は、直近の有効値(1.5秒以内・最大5個)の中央値でならす。
        # 縦板の点が少ない距離では、出たり出なかったりするため
        self.lidar_hist = [(t_, d_) for t_, d_ in getattr(self, 'lidar_hist', []) if now - t_ < 1.5]
        if ti is None:
            self.lidar_hist = []
        else:
            if ti['dist'] is not None:
                # LiDAR と画像の値は数十cm違うことがあり、出どころが入れ替わるたびに目標が飛ぶ。
                # 直近(1秒以内・最大5個)の中央値でならす
                self.lidar_hist = [(t_, d_) for t_, d_ in self.lidar_hist if now - t_ < 1.0]
                self.lidar_hist = (self.lidar_hist + [(now, ti['dist'])])[-self.smooth_n:]
                ti['dist_unsmoothed'] = ti['dist']
                ti['dist'] = float(np.median([d_ for _, d_ in self.lidar_hist]))

        # 縦板の位置と向きは直近2秒の中央値で出す(0.5秒ぶんの点群1回だと向きが ±5度ばらつく)
        self.plate_hist = [h for h in self.plate_hist if now - h[0] < 2.0] if ti is not None else []
        if ti is not None and ti.get('plate'):
            pl = ti['plate']
            self.plate_hist.append((now, pl['x'], pl['y'], pl['axis_deg'], pl['dist']))
        if len(self.plate_hist) >= 5:
            hx = np.array([h[1:] for h in self.plate_hist])
            med = np.median(hx, 0)
            self.plate_pub.publish(String(data=json.dumps({
                't': round(now, 2), 'x': round(float(med[0]), 3), 'y': round(float(med[1]), 3),
                'axis_deg': round(float(med[2]), 1), 'dist': round(float(med[3]), 3),
                'axis_spread_deg': round(float(np.percentile(hx[:, 2], 90) - np.percentile(hx[:, 2], 10)), 1),
                'pos_spread': round(float(max(np.ptp(hx[:, 0]), np.ptp(hx[:, 1]))), 3),
                'samples': len(self.plate_hist), 'standing': bool(self.standing)})))
        kv.update({'detected': 'true' if ti else 'false', 'n_dets': str(len(dets)), 'ambiguity': '0.0',
                   'infer_ms': f'{infer_ms:.0f}', 'fps': f'{self.fps:.1f}', 'tick_ms': f'{self.tick_ms:.0f}',
                   'cloud_age': '' if not clouds else f'{now - clouds[-1][0]:.2f}',
                   'cam_height': f'{cam_h:.3f}', 'cam_height_source': h_src,
                   'body_pitch_up_deg': f'{-math.degrees(tilt):.1f}',
                   'cloud_points': str(0 if pts is None else len(pts)), 'cloud_front_points': str(n_front)})
        if ti:
            kv.update({'conf': f"{ti['conf']:.2f}", 'bearing_deg': f"{math.degrees(ti['bearing']):.1f}",
                       'clipped_bottom': str(ti['clipped']).lower(),
                       'dist_ground': '' if ti['d_ground'] is None else f"{ti['d_ground']:.3f}",
                       'dist_lidar': '' if ti['d_lidar'] is None else f"{ti['d_lidar']:.3f}",
                       'lidar_points': str(ti['n_lidar']), 'lidar_bias': f'{self.lidar_bias:.2f}',
                       'dist_lidar_raw': '' if ti.get('d_lidar_uncorrected') is None else f"{ti['d_lidar_uncorrected']:.3f}",
                       'distance': '' if ti['dist'] is None else f"{ti['dist']:.3f}",
                       'dist_image': '' if ti.get('d_img') is None else f"{ti['d_img']:.3f}", 'near_by_image': str(ti.get('near', False)).lower(),
                       'distance_source': ti['src'],
                       'plate_axis_deg': '' if not ti.get('plate') else f"{ti['plate']['axis_deg']:.1f}",
                       'plate_dist': '' if not ti.get('plate') else f"{ti['plate']['dist']:.3f}"})
            self.guide_pub.publish(String(data=guidance_text(ti['bearing'], ti['dist'], self.standoff)))
            if ti['dist'] is not None:
                ps = PoseStamped()
                ps.header.stamp = diag.header.stamp
                ps.header.frame_id = 'go2_front_camera'
                ps.pose.position.x = ti['dist'] * math.cos(ti['bearing'])
                ps.pose.position.y = ti['dist'] * math.sin(ti['bearing'])
                ps.pose.position.z = -cam_h
                q = quat_facing(ti['bearing'])
                ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
                self.pose_pub.publish(ps)
                st.level, st.message = DiagnosticStatus.OK, 'パネル検出'
            else:
                st.level, st.message = DiagnosticStatus.WARN, '検出したが距離が出ない(姿勢は出していません)'
        else:
            st.level, st.message = DiagnosticStatus.WARN, '未検出'
        self.dets_pub.publish(String(data=json.dumps(
            [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in i.items()} for i in infos])))
        self._finish(diag, st, kv)

        if self.save_dir:      # 後から調べられるよう、毎フレームの結果を1行ずつ残す
            if self.frame_log is None:
                self.frame_log = open(os.path.join(self.save_dir, time.strftime('frames_%m%d_%H%M%S.jsonl')), 'a')
            self.frame_log.write(json.dumps({'t': round(now, 3), 'cam_h': round(cam_h, 3), 'n_dets': len(dets),
                                             'pitch_up': round(-math.degrees(tilt), 2), 'n_recent': 0 if self.pts_recent is None else len(self.pts_recent),
                                             'cloud_age': None if not clouds else round(now - clouds[-1][0], 2), 'tick_ms': round(self.tick_ms),
                                             'target': None if ti is None else {k: (round(v, 3) if isinstance(v, float) else v) for k, v in ti.items()}},
                                            ensure_ascii=False) + '\n')
            self.frame_log.flush()

        if self.save_dir and now - self.last_save >= self.save_period:
            self.last_save = now
            cv2.imwrite(os.path.join(self.save_dir, time.strftime('go2live%m%d%H%M%S') + f'_f{int(now * 10) % 100000:05d}.jpg'),
                        frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if self.save_cloud and clouds:
                # 列: x, y, z, 何秒前の点か
                np.save(os.path.join(self.save_dir, time.strftime('cloud%m%d%H%M%S') + f'_f{int(now * 10) % 100000:05d}.npy'),
                        np.concatenate([np.column_stack([c[1], np.full(len(c[1]), now - c[0], np.float32)]) for c in clouds]))
        if self.snap_req and self.save_dir:
            sd = os.path.join(self.save_dir, 'snapshots')
            os.makedirs(sd, exist_ok=True)
            base = os.path.join(sd, self.snap_req)
            cv2.imwrite(base + '.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            np.save(base + '_cloud.npy', pts if pts is not None else np.zeros((0, 3), np.float32))
            with open(base + '.json', 'w') as f:
                json.dump({'infos': infos, 'target': None if ti is None else infos.index(ti), 'cam_height': cam_h,
                           'cam_height_source': h_src, 'floor': floor, 'kv': kv}, f, ensure_ascii=False, default=float)
            self.get_logger().info(f'スナップショット保存: {base}.jpg / _cloud.npy / .json')
        self.snap_req = None
        if self.raw_pub.get_subscription_count() > 0:
            small = cv2.resize(frame, (640, int(round(H * 640 / W))), interpolation=cv2.INTER_AREA)
            ok, enc = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if ok:
                m = CompressedImage()
                m.header.stamp = diag.header.stamp
                m.header.frame_id = 'go2_front_camera'
                m.format = 'jpeg'
                m.data = enc.tobytes()
                self.raw_pub.publish(m)
        if self.publish_image:
            self._publish_image(frame, dets, infos, tgt, diag.header.stamp)
        self.tick_ms = (time.time() - t_tick) * 1000

    def _measure(self, dt, W, H, cam_h, pts, floor):
        conf, x1, y1, x2, y2 = dt
        g = self.geom
        u = (x1 + x2) / 2
        bearing = g.bearing(u)
        clipped = y2 >= H - 4
        gp = g.ground_point(u, y2, cam_h)
        d_ground = math.hypot(*gp) if gp else None
        b_hi, b_lo = g.bearing(x1), g.bearing(x2)   # 左端のほうが方位は大きい

        # 立位: 画像だけからの距離(検出枠の下辺の行)。720行の画像で合わせた式なので、行は720行換算にする。
        # 式が出すのは前方向の距離なので、斜めにある鋼板は方位の余弦で割って直線距離にする
        # (12/1: 方位-27度の鋼板で 1.65m と出たが、向き直ったあとは 2.1m 前後だった)
        row = y2 * 720.0 / H
        d_img, near = None, False
        if self.standing:
            if row >= self.img_sat:
                near = True          # 板の手前の縁が画面下端。正面なら縦板まで約0.9m以内、斜めだと約1.3m以内
            elif row - self.img_c > 20:
                d_img = self.img_k / (row - self.img_c) / max(0.5, math.cos(bearing))

        # LiDAR で探す範囲(補正前の値で指定)。
        #   立位: 画像の距離の -0.4m〜+0.5m。近い(near)ときは 1.4m まで。奥の箱・壁や手前の別の物を拾わないため
        #         (12/1: 画像と比べて採否を決めるだけだと、奥の物(2.9m)が選ばれている間は鋼板の点が使われなかった)
        #   伏せ: 床面仮定の 0.5倍〜2.2倍+0.3m。枠が下端で切れていれば、床が見える限界+板の奥行きまで
        bias = self.lidar_bias
        if self.standing and d_img is not None:
            r_lo, r_hi = max(0.15, min(d_img - 0.4, self.far_lo_ratio * d_img) + bias), d_img + 0.5 + bias
        elif self.standing and near:
            r_lo, r_hi = 0.15, 1.4 + bias
        elif clipped or d_ground is None:
            r_lo, r_hi = 0.15, g.min_ground_range(cam_h) + 0.6
        else:
            r_lo, r_hi = max(0.15, 0.5 * d_ground), 2.2 * d_ground + 0.3
        # まず直近の点群だけで探す(遅れが小さい)。点が足りなければ貯めた全部で探す
        d_lidar_raw, n_lidar, win = None, 0, 'none'
        if getattr(self, 'pts_recent', None) is not None:
            d_lidar_raw, n_lidar = lidar_range(self.pts_recent, b_lo, b_hi, self.cam_xyz, floor, margin=0.0,
                                               r_min=r_lo, r_max=r_hi, min_points=6)
            win = 'recent'
        if d_lidar_raw is None:
            d_lidar_raw, n_lidar = lidar_range(pts, b_lo, b_hi, self.cam_xyz, floor, margin=0.0, r_min=r_lo, r_max=r_hi,
                                               min_points=6)
            win = 'full' if d_lidar_raw is not None else 'none'
        d_lidar = None if d_lidar_raw is None else max(0.05, d_lidar_raw - bias)
        # 縦板の位置と向き(貯めた点群ぜんぶで。点が多いほうが向きが安定する)
        plate = None
        if d_lidar_raw is not None:
            pf = plate_front(pts, floor, self.cam_xyz, b_lo, b_hi, d_lidar_raw, bias, b_center=bearing)
            if pf is not None:
                plate = {'x': pf['aim'][0], 'y': pf['aim'][1], 'axis_deg': pf['axis_deg'], 'dist': pf['dist'],
                         'n': pf['n'], 'len': pf['len']}

        if self.dist_src == 'ground':
            dist, src = (None, 'none') if clipped else (d_ground, 'ground')
        elif self.dist_src == 'lidar':
            dist, src = d_lidar, 'lidar'
        elif d_lidar is not None:      # 探す範囲を絞ってあるので、見つかれば採用
            dist, src = d_lidar, 'lidar'
        elif self.standing:
            if d_img is not None:
                dist, src = d_img, 'image'       # LiDAR に縦板が写らない -> 画像の値(粗い)
            else:
                dist, src = None, 'none'         # 近いのに LiDAR が取れない -> 出さない(接近制御は見失いで止まる)
        else:                          # 伏せで取れなければ床面仮定(粗い)。枠が下端で切れていれば出さない
            dist, src = (None, 'none') if clipped else (d_ground, 'ground')
        if dist is None:
            src = 'none'
        return {'conf': conf, 'box': [round(x1), round(y1), round(x2), round(y2)], 'bearing': bearing,
                'clipped': bool(clipped), 'd_img': d_img, 'near': near, 'd_ground': d_ground, 'd_lidar': d_lidar,
                'd_lidar_uncorrected': d_lidar_raw, 'n_lidar': n_lidar, 'dist': dist, 'src': src,
                'win': win, 'r_lo': r_lo - bias, 'r_hi': r_hi - bias, 'plate': plate}

    def _finish(self, diag, st, kv):
        st.values = [KeyValue(key=k, value=v) for k, v in kv.items()]
        diag.status = [st]
        self.diag_pub.publish(diag)

    def _publish_image(self, frame, dets, infos, tgt, stamp):
        v = frame.copy()
        for dt, i in zip(dets, infos):
            col = (0, 255, 0) if dt is tgt else (0, 200, 255)
            x1, y1, x2, y2 = i['box']
            cv2.rectangle(v, (x1, y1), (x2, y2), col, 3)
            txt = f"{i['conf']:.2f} {math.degrees(i['bearing']):+.0f}deg"
            if i['dist'] is not None:
                txt += f" {i['dist']:.2f}m({i['src']})"
            cv2.putText(v, txt, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2, cv2.LINE_AA)
        v = cv2.resize(v, (v.shape[1] // 2, v.shape[0] // 2))
        ok, enc = cv2.imencode('.jpg', v, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            m = CompressedImage()
            m.header.stamp = stamp
            m.header.frame_id = 'go2_front_camera'
            m.format = 'jpeg'
            m.data = enc.tobytes()
            self.img_pub.publish(m)


def main():
    rclpy.init()
    node = PanelDetectorNode()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.cam.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
