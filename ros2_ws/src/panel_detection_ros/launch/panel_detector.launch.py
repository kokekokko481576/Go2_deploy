"""パネル検出ノードだけを起動する(機体には何も送らない)。

  # 実機の前方カメラで
  ros2 launch panel_detection_ros panel_detector.launch.py
  # 学習素材を貯めながら
  ros2 launch panel_detection_ros panel_detector.launch.py save_dir:=$HOME/panel_detect/data/go2_live
  # 機体なし(フォルダの画像を流す。歪み補正済みの画像を置くこと)
  ros2 launch panel_detection_ros panel_detector.launch.py source:=dir:$HOME/panel_detect/data/go2_view

画面で見る: ros2 run rqt_image_view rqt_image_view /panel_detector_node/image/compressed
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('source', default_value='go2'),
        DeclareLaunchArgument('iface', default_value='enp2s0'),
        DeclareLaunchArgument('conf', default_value='0.4'),
        DeclareLaunchArgument('model', default_value=''),   # 空なら同梱の ONNX。差し替えるときはパスを渡す
        DeclareLaunchArgument('distance_source', default_value='auto'),
        DeclareLaunchArgument('camera_height', default_value='-1.0'),
        DeclareLaunchArgument('save_dir', default_value=''),
    ]
    is_dir = PythonExpression(["'", LaunchConfiguration('source'), "'.startswith('dir:')"])
    detector = Node(
        package='panel_detection_ros', executable='panel_detector_node',
        name='panel_detector_node', output='screen',
        parameters=[{'source': LaunchConfiguration('source'), 'iface': LaunchConfiguration('iface'),
                     'conf': LaunchConfiguration('conf'), 'model': LaunchConfiguration('model'),
                     'distance_source': LaunchConfiguration('distance_source'),
                     'camera_height': LaunchConfiguration('camera_height'),
                     'save_dir': LaunchConfiguration('save_dir'),
                     'undistort': PythonExpression(['not ', is_dir])}])
    return LaunchDescription(args + [detector])
