"""栈已经在跑时「再抓一次」：只起编排器 + 只托管它的管理器，抓完自动退出。

替代原来的
    ros2 run dm_armx_visual_grasp pick_place_orchestrator --ros-args --params-file ...
—— 编排器现在是 lifecycle 节点，直接 `ros2 run` 会停在 unconfigured。

前置条件：`pick_place_full.launch.py` 起的那套栈还在跑（且
`shutdown_on_finish:=false`，否则抓完就收工了）。方块放回相机视野内再执行。

用法：
    ros2 launch dm_armx_visual_grasp grasp_once.launch.py
    ros2 launch dm_armx_visual_grasp grasp_once.launch.py target_timeout:=60.0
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
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    vis_params = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'config', 'visual_grasp.yaml')

    target_timeout = DeclareLaunchArgument(
        'target_timeout', default_value='30.0',
        description='激活后等视觉目标稳定的超时（s）')

    orchestrator = LifecycleNode(
        package='dm_armx_visual_grasp',
        executable='pick_place_orchestrator',
        name='pick_place_orchestrator',
        namespace='',
        output='screen',
        parameters=[
            vis_params,
            {'target_timeout': ParameterValue(
                LaunchConfiguration('target_timeout'), value_type=float)},
        ],
    )

    # 只托管编排器；栈里其它节点由 pick_place_full 的管理器管着，不要重复托管
    manager = Node(
        package='dm_armx_lifecycle',
        executable='lifecycle_manager',
        name='lifecycle_manager_once',
        output='screen',
        parameters=[{
            'autostart': True,
            'startup_timeout': 15.0,
            'transition_timeout': 10.0,
            'health_period': 0.5,
            'shutdown_on_terminal_exit': True,
            # 栈已经起来了：只确认"能接活"和"有视觉目标流"
            'preflight': ['service:/pick_place/run', 'topic:/vision/target'],
            'managed_nodes': ['pick_place_orchestrator'],
            'terminal_nodes': ['pick_place_orchestrator'],
        }],
    )

    shutdown_when_done = RegisterEventHandler(
        OnProcessExit(
            target_action=manager,
            on_exit=[
                LogInfo(msg='本次抓取结束 → launch 退出'),
                OpaqueFunction(function=shutdown_once('grasp_once finished')),
            ],
        )
    )

    return LaunchDescription([target_timeout, orchestrator, manager, shutdown_when_done])
