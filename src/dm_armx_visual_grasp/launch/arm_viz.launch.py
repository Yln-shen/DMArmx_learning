"""一条命令起「真机 + RViz(含相机坐标/视锥) + 方块」。

包含：
  - dm_armx_bringup/dm_armx.launch.xml   机械臂 + ros2_control + move_group + RViz
  - usb_camera + detector                相机与方块检测
  - vision_bridge                        静态 TF(base_link→camera_optical_frame)
                                         + 相机视锥 + 方块 Marker

RViz 用的 moveit.rviz 里已经配好 TF 和 CameraMarker 两个显示；
方块会跟随检测结果，检测不到时停在 cube_marker_xyz（默认原抓取点）。

用法：
    ros2 launch dm_armx_visual_grasp arm_viz.launch.py
    ros2 launch dm_armx_visual_grasp arm_viz.launch.py camera_index:=5
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_launch = os.path.join(
        get_package_share_directory('dm_armx_bringup'), 'launch', 'dm_armx.launch.xml')
    vis_params = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'config', 'visual_grasp.yaml')
    detector_params = os.path.join(
        get_package_share_directory('detector'), 'config', 'detector_params.yaml')
    # 相机内参随包安装，避免依赖工作区绝对路径
    intrinsics = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'config', 'ost.yaml')

    camera_index = DeclareLaunchArgument(
        'camera_index', default_value='4',
        description='USB 相机设备号（/dev/video4 → 4）；device_path 存在时以它为准')
    device_path = DeclareLaunchArgument(
        'device_path',
        default_value='/dev/v4l/by-id/usb-Generic_USB_Webcam_CN4700KU0001NP1110-video-index0',
        description='USB 相机的稳定路径（by-id）；不存在时自动退回 camera_index')

    arm = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(bringup_launch),
        launch_arguments={'serial_port': '/dev/dm_can'}.items(),
    )

    camera = Node(
        package='usb_camera', executable='usb_camera_node', output='screen',
        parameters=[{
            'camera_index': LaunchConfiguration('camera_index'),
            'device_path': LaunchConfiguration('device_path'),
            'camera_info_url': 'file://' + intrinsics,
            'fps': 30.0,
            'frame_width': 640,
            'frame_height': 480,
        }],
    )

    detector = Node(
        package='detector', executable='cube_detector_node', output='screen',
        parameters=[detector_params],
    )

    bridge = Node(
        package='dm_armx_visual_grasp', executable='vision_bridge', output='screen',
        parameters=[vis_params],
    )

    # 相机节点一旦退出（找不到设备 / 运行中掉线 / 被 Ctrl-C），整条 launch 一起收工。
    # 否则 detector、vision_bridge 会对着没有图像流的输入空转，也容易掩盖故障。
    shutdown_on_camera_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=camera,
            on_exit=[EmitEvent(event=Shutdown(reason='usb_camera_node 已退出'))],
        )
    )

    return LaunchDescription([
        camera_index, device_path, arm, camera, detector, bridge, shutdown_on_camera_exit,
    ])
