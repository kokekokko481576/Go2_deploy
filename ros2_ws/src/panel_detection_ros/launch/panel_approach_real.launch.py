"""実機でパネル(鋼板)へ接近する。パネル検出 -> 接近制御(turn-drive-turn) -> 安全フィルタ -> ブリッジ。

go2_cmd_vel_bridge/launch/approach_real.launch.py のマーカー検出をパネル検出に差し替えたもの。
**2026-11-30 時点、実機では未検証。** まず dry_run のまま(既定)ログと ~/state を見ること。

  # 1. 速度指令を出さずに確認(既定)。検出と接近制御だけ起動し、安全フィルタとブリッジは起動しない
  ros2 launch panel_detection_ros panel_approach_real.launch.py
  # 2. 実走行
  ros2 launch panel_detection_ros panel_approach_real.launch.py dry_run:=false
  # 有効化(これを送るまで動かない)
  ros2 topic pub --once /marker_approach_node/enable std_msgs/msg/Bool "{data: true}"

非常停止: go2_cmd_vel_bridge/scripts/estop.sh を別ターミナルで打てる状態にしておくこと。

マーカーとの違い:
  - **use_normal は false 固定**。パネルの面の向きは分からないので、視線上の standoff 点へ寄る
  - standoff は base_link から「板の手前の縁」までの距離。既定 1.05m(カメラから約0.72m)。
    床面仮定で距離が出るのは、板の縁が画面に入っている間だけ(カメラ高さ0.33mで約0.69mより遠く)。
    それより寄るには LiDAR の距離が要る(distance_source:=auto で、枠が下端で切れたら LiDAR に切り替わる)。
    **LiDARで縦板までの距離が安定して出るかは未確認。** 出るようなら standoff を詰める
  - min_distance(近づきすぎで停止)は 0.5m にしてある
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('standoff', default_value='1.05'),
        DeclareLaunchArgument('conf', default_value='0.4'),
        DeclareLaunchArgument('model', default_value=''),   # 空なら同梱の ONNX。差し替えるときはパスを渡す
        DeclareLaunchArgument('distance_source', default_value='auto'),
        DeclareLaunchArgument('camera_height', default_value='-1.0'),
        DeclareLaunchArgument('settle_time', default_value='0.7'),
        # 直進を何m手前で切るか。マーカー用の既定は0.10mだが、パネルは距離の読みが約0.5秒遅れるぶん行き過ぎる。
        # 12/1 の実走行1回目(既定0.10)で 8cm 行き過ぎたので 0.16 にした(1回だけの値。走らせて詰める)。
        # **pos_tolerance(0.175)より小さくすること。** 以上にすると接近制御が起動時に不整合で終了する
        # (12/1 に 0.18 を入れて実際に起動に失敗した)
        DeclareLaunchArgument('stop_lead_distance', default_value='0.16'),
        DeclareLaunchArgument('turn_lead_deg', default_value='6.9'),
        DeclareLaunchArgument('bridge_max_vx', default_value='0.45'),
        DeclareLaunchArgument('trace_csv', default_value=''),
        DeclareLaunchArgument('save_dir', default_value=''),
        # true にすると、接近の有効化〜完了を1エピソードとして NaVILA の学習データを記録する
        DeclareLaunchArgument('record_navila', default_value='false'),
        DeclareLaunchArgument('navila_out_dir', default_value='~/navila_setup/training_data_real_target'),
        # 横付け(12/3)。正面で止まった後に /side_approach_node/enable へ true を送ると、鋼板の横へ回り込む。
        # side_distance = 横付けしたときの機体中心→縦板[m](足の列0.142 + すき間 + 縁→縦板0.15。すき間0.35mなら0.64)
        # side_lead_in  = 鋼板に沿った最後の直進[m]。0 なら横付け位置へ直行してその場で回る
        DeclareLaunchArgument('side_distance', default_value='0.64'),
        DeclareLaunchArgument('side_lead_in', default_value='0.0'),
        DeclareLaunchArgument('side_plate_on', default_value='auto'),
        DeclareLaunchArgument('side_trace_csv', default_value=''),
    ]
    detector = Node(
        package='panel_detection_ros', executable='panel_detector_node',
        name='panel_detector_node', output='screen',
        parameters=[{'iface': 'enp2s0', 'conf': LaunchConfiguration('conf'), 'model': LaunchConfiguration('model'),
                     'distance_source': LaunchConfiguration('distance_source'),
                     'camera_height': LaunchConfiguration('camera_height'),
                     # 歩いている間は、貯めた点群が機体の動きの分だけ古くなる(0.3m/sで1秒=0.3m)。
                     # 接近中は窓を短くして遅れを減らす(立位0.5秒でも縦板の点は数十個ある)
                     'cloud_window': 0.5,
                     'save_cloud': True,     # 走行中の点群を1秒ごとに残す(12/3。後から距離の出し方を検証するため)
                     # ~/guidance(NaVILA用の正解)の「止まる」距離を、接近制御の停止距離にそろえる。
                     # 検出ノードの standoff はカメラ基準なので、カメラの取り付け位置 0.333m を引く
                     'standoff': PythonExpression([LaunchConfiguration('standoff'), ' - 0.333']),
                     'save_dir': LaunchConfiguration('save_dir')}])
    approach = Node(
        package='marker_approach', executable='approach_node',
        name='marker_approach_node', output='screen',
        parameters=[{'dry_run': LaunchConfiguration('dry_run'),
                     'standoff': LaunchConfiguration('standoff'),
                     'use_normal': False,
                     'min_distance': 0.5,
                     'settle_time': LaunchConfiguration('settle_time'),
                     'stop_lead_distance': LaunchConfiguration('stop_lead_distance'),
                     # 直進中に検出が0.25秒途切れたら、見失い判定(0.5秒)を待たずに止めて待つ(12/3)
                     'drive_stale_stop': 0.25,
                     'trace_csv': LaunchConfiguration('trace_csv'),
                     'camera_x': 0.333, 'camera_y': 0.0, 'camera_z': 0.035,
                     'camera_pitch_deg': 0.0,
                     'turn_lead_angle_deg': LaunchConfiguration('turn_lead_deg')}],
        remappings=[('marker_pose', '/panel_detector_node/pose'),
                    ('marker_diagnostics', '/panel_detector_node/diagnostics')])
    # 以下2つは approach_real.launch.py と同じ値
    # **dry_run のときは安全フィルタとブリッジを起動しない**(機体へ向かう経路そのものを作らない)
    safety = Node(
        package='cmd_vel_safety', executable='cmd_vel_safety_node',
        name='cmd_vel_safety_node', output='screen',
        condition=UnlessCondition(LaunchConfiguration('dry_run')),
        parameters=[{'max_linear_x': 0.45, 'max_linear_y': 0.0,
                     'max_angular_z': 1.10, 'max_linear_accel': 0.6,
                     'max_angular_accel': 1.5, 'watchdog_timeout': 0.3}])
    bridge = Node(
        package='go2_cmd_vel_bridge', executable='go2_cmd_vel_bridge_node',
        name='go2_cmd_vel_bridge_node', output='screen',
        condition=UnlessCondition(LaunchConfiguration('dry_run')),
        parameters=[{'watchdog_timeout': 0.3, 'enable_obstacle_avoidance': True,
                     'max_vx': LaunchConfiguration('bridge_max_vx'),
                     'max_vy': 0.0, 'max_wz': 1.10}])
    logger = Node(
        package='panel_detection_ros', executable='navila_logger_node',
        name='navila_logger_node', output='screen',
        condition=IfCondition(LaunchConfiguration('record_navila')),
        parameters=[{'out_dir': LaunchConfiguration('navila_out_dir'), 'follow_approach': True,
                     'standoff': PythonExpression([LaunchConfiguration('standoff'), ' - 0.333'])}])
    side = Node(
        package='panel_detection_ros', executable='side_approach_node',
        name='side_approach_node', output='screen',
        parameters=[{'dry_run': LaunchConfiguration('dry_run'),
                     'side_distance': LaunchConfiguration('side_distance'),
                     'lead_in': LaunchConfiguration('side_lead_in'),
                     'plate_on': LaunchConfiguration('side_plate_on'),
                     'trace_csv': LaunchConfiguration('side_trace_csv')}])
    return LaunchDescription(args + [detector, approach, safety, bridge, logger, side])
