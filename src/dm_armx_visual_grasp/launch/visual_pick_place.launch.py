import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'config', 'visual_grasp.yaml')

    bridge = Node(
        package='dm_armx_visual_grasp',
        executable='vision_bridge',
        name='vision_bridge',
        output='screen',
        parameters=[params],
    )

    orchestrator = Node(
        package='dm_armx_visual_grasp',
        executable='pick_place_orchestrator',
        name='pick_place_orchestrator',
        output='screen',
        parameters=[params],
    )

    return LaunchDescription([bridge, orchestrator])
