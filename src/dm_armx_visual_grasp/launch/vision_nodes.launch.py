"""视觉链路的三个节点：camera（普通节点）+ detector（普通节点）+ vision_bridge（lifecycle）。

为什么单独拆一个文件
--------------------
`arm_viz.launch.py` 和 `pick_place_full.launch.py` 都要这三个节点，但它们托管的
lifecycle 节点集合不一样（一个只管视觉桥，一个要管到 MTC / 编排器）。管理器只能有
一个，所以"节点"和"管理器"在这里分开：本文件只起节点，由上层 launch 决定谁来管。

当前生命周期状态：
    usb_camera_node   普通节点（保持 `ros2 run` 即可用的手工标定流程）
    detector          LifecycleNode（activate 后才订阅 /image_raw 并起工作线程）
    vision_bridge     LifecycleNode（activate 后才订阅 /detector/cube_info）
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

from dm_armx_lifecycle.launch_utils import shutdown_once
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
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

    # 注意节点名是 detector（不是可执行文件名）：lifecycle 服务在 /detector/change_state
    detector = LifecycleNode(
        package='detector',
        executable='cube_detector_node',
        name='detector',
        namespace='',
        output='screen',
        parameters=[detector_params],
    )

    # lifecycle 节点：由上层 launch 的 lifecycle_manager 负责 configure/activate
    bridge = LifecycleNode(
        package='dm_armx_visual_grasp',
        executable='vision_bridge',
        name='vision_bridge',
        namespace='',
        output='screen',
        parameters=[vis_params],
    )

    # 相机节点一旦退出（找不到设备 / 运行中掉线 / 被 Ctrl-C），整条 launch 一起收工。
    # 否则 detector、vision_bridge 会对着没有图像流的输入空转，也容易掩盖故障。
    shutdown_on_camera_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=camera,
            on_exit=[
                LogInfo(msg='usb_camera_node 已退出 → 整条 launch 收工'),
                OpaqueFunction(function=shutdown_once('usb_camera_node 已退出')),
            ],
        )
    )

    return LaunchDescription([
        camera_index, device_path,
        camera, detector, bridge,
        shutdown_on_camera_exit,
    ])
