"""单独跑「MTC 服务端 + 夹爪 action server」，并托管夹爪的生命周期。

组成：
  pick_place_nodes.launch.py   MTC（普通节点）+ 夹爪 server（LifecycleNode）
  lifecycle_manager_mtc        等 /gripper_controller/follow_joint_trajectory 出现，
                               再按序 configure+activate
                               /gripper_grasp_server → /mtc_tutorial

为什么这里需要管理器：
  夹爪 server 已是 lifecycle 节点，没有 activate 就不会创建
  `/gripper_grasp_server/grasp` 这个 action。管理器把"等控制器起来"和"放行夹爪"
  写成顺序，而不是 sleep。

用法（先起 arm_viz 或 dm_armx.launch.xml，否则 preflight 会一直等控制器）：
    ros2 launch dm_armx_bringup pick_place_demo.launch.py execute:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nodes_launch = os.path.join(
        get_package_share_directory('dm_armx_bringup'), 'launch', 'pick_place_nodes.launch.py')

    declare_execute = DeclareLaunchArgument(
        'execute', default_value='false',
        description='false=只规划（默认）；true=按 stage 顺序真正执行（会驱动真机）')
    declare_dry_run = DeclareLaunchArgument(
        'dry_run', default_value='false',
        description='true=打印每段但不真动（配合 execute:=true 用来空跑验证）')

    nodes = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nodes_launch),
        launch_arguments={
            'execute': LaunchConfiguration('execute'),
            'dry_run': LaunchConfiguration('dry_run'),
        }.items(),
    )

    manager = Node(
        package='dm_armx_lifecycle',
        executable='lifecycle_manager',
        name='lifecycle_manager_mtc',
        output='screen',
        parameters=[{
            'autostart': True,
            'startup_timeout': 60.0,
            'transition_timeout': 15.0,
            'health_period': 1.0,
            'shutdown_on_terminal_exit': False,
            # 夹爪服务器依赖控制器已经 active（否则 action server 起来了也发不出轨迹）
            'preflight': ['action:/gripper_controller/follow_joint_trajectory'],
            # 顺序 = 依赖顺序：夹爪先能接 goal，MTC 再开放 /pick_place/run
            'managed_nodes': ['gripper_grasp_server', 'mtc_tutorial'],
        }],
    )

    return LaunchDescription([declare_execute, declare_dry_run, nodes, manager])
