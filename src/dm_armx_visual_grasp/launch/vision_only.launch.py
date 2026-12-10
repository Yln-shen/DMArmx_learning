"""只起视觉链路（相机 + detector + vision_bridge）并托管它们的生命周期。

用途：分步调试。臂栈已经用 `dm_armx.launch.xml` 单独起时，不要再用
`arm_viz.launch.py`（它会再起一套臂栈，两个 controller_manager 会互相干扰），
用本文件只补视觉部分。

组成：
    vision_nodes.launch.py   camera(普通) + detector(lifecycle) + vision_bridge(lifecycle)
    lifecycle_manager_vision 等 /camera_info 有数据 → detector → vision_bridge

用法：
    ros2 launch dm_armx_visual_grasp vision_only.launch.py
    ros2 launch dm_armx_visual_grasp vision_only.launch.py camera_index:=5
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    vision_launch = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'launch', 'vision_nodes.launch.py')

    camera_index = DeclareLaunchArgument(
        'camera_index', default_value='4',
        description='USB 相机设备号（/dev/video4 → 4）；device_path 存在时以它为准')
    device_path = DeclareLaunchArgument(
        'device_path',
        default_value='/dev/v4l/by-id/usb-Generic_USB_Webcam_CN4700KU0001NP1110-video-index0',
        description='USB 相机的稳定路径（by-id）；不存在时自动退回 camera_index')

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(vision_launch),
        launch_arguments={
            'camera_index': LaunchConfiguration('camera_index'),
            'device_path': LaunchConfiguration('device_path'),
        }.items(),
    )

    manager = Node(
        package='dm_armx_lifecycle',
        executable='lifecycle_manager',
        name='lifecycle_manager_vision',
        output='screen',
        parameters=[{
            'autostart': True,
            'startup_timeout': 30.0,
            'transition_timeout': 10.0,
            'health_period': 1.0,
            'shutdown_on_terminal_exit': False,
            'preflight': ['topic:/camera_info'],
            'managed_nodes': ['detector', 'vision_bridge'],
        }],
    )

    return LaunchDescription([camera_index, device_path, vision, manager])
