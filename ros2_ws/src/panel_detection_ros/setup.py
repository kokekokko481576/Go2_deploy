from setuptools import setup
import os
from glob import glob

package_name = 'panel_detection_ros'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'models'), glob('models/*.onnx')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='riku',
    maintainer_email='riku@todo.todo',
    description='防撓パネル(鋼板)の検出ノード',
    license='MIT',
    entry_points={
        'console_scripts': [
            'panel_detector_node = panel_detection_ros.panel_detector_node:main',
            'panel_dist_check = panel_detection_ros.dist_check:main',
            'navila_logger_node = panel_detection_ros.navila_logger_node:main',
            'panel_side_plan = panel_detection_ros.side_tools:plan_main',
            'panel_side_check = panel_detection_ros.side_tools:check_main',
            'side_approach_node = panel_detection_ros.side_approach_node:main',
        ],
    },
)
