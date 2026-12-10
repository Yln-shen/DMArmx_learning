"""一条命令起「真机 + RViz(含相机坐标/视锥) + 方块」，并托管视觉桥的生命周期。

组成：
  - dm_armx_bringup/dm_armx.launch.xml   机械臂 + ros2_control + move_group + RViz
  - vision_nodes.launch.py               camera + detector + vision_bridge（后两者是节点定义）
  - lifecycle_manager                    先等 /camera_info 有数据，再按序
                                         configure+activate detector → vision_bridge

为什么这里必须有管理器
----------------------
`vision_bridge` 已经是 lifecycle 节点：没有 configure/activate 它不会发布
`/vision/target`。管理器保证"相机和检测先出数据，视觉桥再开始工作"，
顺序由 preflight 探针决定，不是由 sleep 决定。

RViz 用的 moveit.rviz 里已经配好 TF 和 CameraMarker 两个显示；
方块会跟随检测结果，检测不到时停在 cube_marker_xyz（默认原抓取点）。

用法：
    ros2 launch dm_armx_visual_grasp arm_viz.launch.py
    ros2 launch dm_armx_visual_grasp arm_viz.launch.py camera_index:=5

观察：
    ros2 lifecycle get /vision_bridge        # 应该是 active [3]
    ros2 topic echo /lifecycle_manager_vision/status   # latched，需要 --qos-durability transient_local
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_launch = os.path.join(
        get_package_share_directory('dm_armx_bringup'), 'launch', 'dm_armx.launch.xml')
    vision_launch = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'launch', 'vision_nodes.launch.py')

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

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(vision_launch),
        launch_arguments={
            'camera_index': LaunchConfiguration('camera_index'),
            'device_path': LaunchConfiguration('device_path'),
        }.items(),
    )

    # 顺序 = 依赖顺序：detector（吃 /image_raw）先激活，vision_bridge（吃 /detector/cube_info）后激活。
    # 相机还是普通节点，所以用 preflight 探针保证"先有内参/图像"。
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
            'managed_nodes': ['detector', 'vision_bridge'],
            'preflight': [
                'topic:/camera_info',
            ],
        }],
    )

    return LaunchDescription([camera_index, device_path, arm, vision, manager])
