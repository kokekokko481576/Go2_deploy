"""crossing_server を起動する(#93)。

  ros2 launch go2d1_crossing crossing.launch.py                # 実機の標準(config/crossing.yaml)
  ros2 launch go2d1_crossing crossing.launch.py dummy:=true    # go2d1_ctrl と LiDAR のノードなしで遷移だけ
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('go2d1_crossing'), 'config', 'crossing.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('dummy', default_value='false'),
        Node(package='go2d1_crossing', executable='crossing_server', name='go2d1_crossing_server', output='screen',
             parameters=[cfg, {'dummy': LaunchConfiguration('dummy')}]),
    ])
