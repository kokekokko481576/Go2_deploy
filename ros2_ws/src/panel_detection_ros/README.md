# panel_detection_ros

防撓パネル(当面は小さい鋼板)を前方カメラの画像からYOLOv8nで検出し、マーカー検出ノードと同じ形式
(`~/pose` と `~/diagnostics`)で目標位置を出す。既存の接近制御(marker_approach)にトピックの付け替えだけでつながる。
検出ノード自体は機体に何も送らない。仕様は `panel_detection_ros/panel_detector_node.py` の冒頭を参照。

## 状態(2026-12-08)

実機で「検出 → 正面の手前で停止(`standoff:=1.20`) → 鋼板に横付け(`side_distance:=0.59`)」まで走らせた。
手順は `docs/実走行手順.md`・`docs/横付け手順.md`。

| 項目 | 状態 |
|---|---|
| 正面の接近 | 正面・斜めとも到達。停止位置は鋼板の手前の縁まで0.75〜0.80m(12/3、4本) |
| 横付け(`side_approach_node`) | 8本中7本完走、接触なし。足の列→部材の縁のすき間は0.16〜0.40m。1本は近接監視で途中停止 |
| 12/3の最後に入れた監視と横の測定の修正 | **実走行では未確認** |
| 鋼板が機体の右に来るときの横の測定 | **不安定**(手前の別の点のかたまりを取り違える疑い) |
| 歩いて止まった後の正面のLiDAR距離 | 回によって0〜10cm奥にずれる(原因未特定) |
| 距離の補正 `lidar_bias_stand`=0.20 の基準 | 巻尺は鋼板の**手前の縁**まで測っていた(12/4に判明)。縦板までの差は約0.06m |

下の「起動」以降には11/30〜12/1の記述が残っている。距離の表の「縦板」の実測値は、立位については上の基準で読み替えること。

## このリポジトリで足りないもの

- **学習済みモデル**は入れていない(公開リポジトリのため)。`models/panel_v5_1130.onnx` を手元で置いてからビルドするか、`model:=<パス>` で渡す
- 実走行(`dry_run:=false`)のブリッジ `go2_cmd_vel_bridge` は、このリポジトリに無い(担当者の手元のワークスペースにある)。`dry_run`(既定)では不要
- Pythonの依存: `onnxruntime`・`opencv`・GStreamer(`gi`)。可視化(`viz_replay.py`)は `Pillow`

## 起動

実機作業の共通環境(CycloneDDSを有線側に固定)を各端末で最初に読み込む。読み込まないとLiDARの点群が届かない:

```bash
source ~/marker_detection/tools/env_real.sh
ros2 launch panel_detection_ros panel_detector.launch.py          # 検出だけ
ros2 run rqt_image_view rqt_image_view /panel_detector_node/image/compressed   # 画面確認(別端末)
ros2 run panel_detection_ros panel_dist_check --ros-args -p label:=stand       # 距離を巻尺と突き合わせて記録(別端末)
```

立位での確認手順は `docs/立位確認手順.md`。

学習素材を貯める: `save_dir:=$HOME/panel_detect/data/go2_live`(補正済みの画像を1秒ごとに保存)。

## NaVILA用データの記録(navila_logger_node)

検出ノードの `~/guidance`(方位と距離から決めた行動)を正解にして、「鋼板まで歩いて手前で止まる」型の
学習データを自動で作る。形式は `~/navila_setup/scripts/25_collect_training_data_real.py` と同じ
(公式と同じ履歴8枚 + 指示文 + 行動)。仕様は `panel_detection_ros/navila_logger_node.py` の冒頭。

```bash
# 接近と一緒に記録(有効化で開始、接近制御の「完了」で終了)
ros2 launch panel_detection_ros panel_approach_real.launch.py record_navila:=true
# 単独で(リモコンで歩かせるときなど)
ros2 run panel_detection_ros navila_logger_node --ros-args -p follow_approach:=false
ros2 topic pub --once /navila_logger_node/record std_msgs/msg/Bool "{data: true}"    # 開始
ros2 topic pub --once /navila_logger_node/finish std_msgs/msg/Empty "{}"             # 着いた(stop を1件足して終了)
```

2026-11-30: 画像フォルダ入力で開始〜終了まで動作確認(8サンプル・全48枚を保存)。**実機の接近での記録は未実施。**

## モデル

`models/panel_v5_1130.onnx`(リポジトリには含まない。YOLOv8n、~/panel_detect で学習した5回目。746枚、うちGo2目線614枚)。差し替えは `model:=<パス>`。
ONNXへの書き出しは Be-Clia機の `~/panel_detect/.venv` で `YOLO(best.pt).export(format="onnx", imgsz=640, opset=12)`。
学習に使っていない伏せ目線の区間での検出率は、信頼度0.4以上で枠の87%(4回目は33%)。立位は未評価。

## 距離について

2通り出して、両方を diagnostics に載せている(dist_ground / dist_lidar)。**基準が違う**ので注意。

| | 測っている所 | 2026-11-30 の実測との差(伏せ、正面、1点だけ) |
|---|---|---|
| LiDAR | 縦板(防撓材)の手前の面 | 実測0.95m に対し 1.04m(+9cm) |
| 床面仮定 | ベース板の手前の縁(検出枠の下辺) | 実測0.80m に対し 0.55〜0.57m(-24cm) |

- `distance_source:=auto`(既定)は、LiDAR が取れればLiDAR、取れなければ床面仮定。
- LiDAR: 床を平面で当てはめ、枠の方位の範囲で床より4〜30cm高い点の「いちばん手前のかたまり」までの距離。
  枠の方位には奥の箱や壁も入るので、全体の分位ではなく手前から探す。縦板は0.95mで約100点/2.6秒写った。
- 床面仮定: カメラ高さと機体の前後の傾きは、LiDAR の床の平面から毎回求める。それでも粗い
  (カメラが低く、俯角1度の誤差が0.8m先で7cm・2m先で数十cm。検出枠の下辺にも余白がある)。
  枠が画面の下端で切れると使えない(立位でカメラから約0.69mより近い床は写らない)。
- LiDARは縦板の点が少ない距離(伏せで1.5m以上)で奥の箱や壁を拾うことがあったので、探す範囲を床面仮定の
  [0.9倍, 2.2倍+0.3m] に絞り、直近5個の中央値でならしている(伏せ・縦板約1.6mで 1.56〜1.59m に安定)。
- **姿勢別の補正を入れている(暫定)**: LiDAR の距離は巻尺より長く出る。立位は +0.19〜0.22m(0.73/0.80/0.92m の3点)、
  伏せは +0.09m(0.95m の1点)。検出ノードはこの差を引いて出す(`lidar_bias_stand`=0.20、`lidar_bias_lie`=0.09、
  カメラ高さ0.28m以上を立位とみなす。補正前は diagnostics の `dist_lidar_raw`)。原因は未特定。
- 12/1: 立位でも、検出ノードだけなら点群は途切れない。11/30 の途切れは温度監視・rqt・記録ツールの同時起動が疑わしい。
- 未確認: 立位での補正後の値、1.2m以上での差、2m以上。
