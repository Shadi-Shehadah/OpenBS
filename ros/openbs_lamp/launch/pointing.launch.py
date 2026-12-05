"""Hand tracker + lamp controller.

    ros2 launch openbs_lamp pointing.launch.py               # camera already running
    ros2 launch openbs_lamp pointing.launch.py camera:=true  # also start rs_launch.py

hand_tracker runs under the Python of the vision venv (MediaPipe and its newer
scipy/OpenCV live there, not in the system Python the rest of the Pi uses):
    python3 -m venv --system-site-packages ~/.venvs/openbs-vision
    ~/.venvs/openbs-vision/bin/pip install mediapipe==0.10.18
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rs_launch = os.path.join(
        get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='false',
                              description='also start the RealSense driver'),
        DeclareLaunchArgument('image_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('vision_python',
                              default_value=os.path.expanduser('~/.venvs/openbs-vision/bin/python3'),
                              description='Python with MediaPipe, used to run hand_tracker'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(rs_launch),
                                 condition=IfCondition(LaunchConfiguration('camera'))),
        Node(package='openbs_lamp', executable='hand_tracker', name='hand_tracker', output='screen',
             prefix=LaunchConfiguration('vision_python'),
             parameters=[{'image_topic': LaunchConfiguration('image_topic')}]),
        Node(package='openbs_lamp', executable='lamp_controller', output='screen'),
    ])
