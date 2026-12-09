"""一条命令跑完整「视觉 → 抓取 → 放置」流程。

组成：
  arm_viz.launch.py                 机械臂 + RViz + 相机 + detector + vision_bridge
  pick_place_demo.launch.py           MTC（execute:=true）+ 夹爪 action server
  pick_place_orchestrator            等目标稳定 → 调 /pick_place/run（延迟 30 s 起，
                                     让相机/detector/move_group 先就绪）

用法：
    ros2 launch dm_armx_visual_grasp pick_place_full.launch.py
    ros2 launch dm_armx_visual_grasp pick_place_full.launch.py camera_index:=5
    ros2 launch dm_armx_visual_grasp pick_place_full.launch.py execute:=false   # 只规划

⚠️ 必须先确认没有别的 bringup 在跑（两个 controller_manager 会互相干扰）：
    ros2 node list | grep -c '^/controller_manager$'   # 必须是 1（或启动前为 0）
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    viz = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'launch', 'arm_viz.launch.py')
    mtc = os.path.join(
        get_package_share_directory('dm_armx_bringup'), 'launch', 'pick_place_demo.launch.py')
    params = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'config', 'visual_grasp.yaml')

    execute = DeclareLaunchArgument(
        'execute', default_value='true',
        description='false = MTC 只规划不执行（不会动真机）')
    camera_index = DeclareLaunchArgument(
        'camera_index', default_value='4', description='USB 相机设备号')
    device_path = DeclareLaunchArgument(
        'device_path',
        default_value='/dev/v4l/by-id/usb-Generic_USB_Webcam_CN4700KU0001NP1110-video-index0',
        description='USB 相机的稳定路径（by-id）')

    viz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(viz),
        launch_arguments={
            'camera_index': LaunchConfiguration('camera_index'),
            'device_path': LaunchConfiguration('device_path'),
        }.items(),
    )

    mtc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(mtc),
        launch_arguments={'execute': LaunchConfiguration('execute')}.items(),
    )

    # 等 bringup / 相机 / detector 起来再触发；否则 orchestrator 会在 10 s 超时里空等
    orchestrator = TimerAction(
        period=30.0,
        actions=[Node(
            package='dm_armx_visual_grasp',
            executable='pick_place_orchestrator',
            name='pick_place_orchestrator',
            output='screen',
            parameters=[params],
        )],
    )

    return LaunchDescription([execute, camera_index, device_path, viz_launch, mtc_launch, orchestrator])
