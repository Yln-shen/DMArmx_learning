"""一条命令跑完整「视觉 → 抓取 → 放置」流程（lifecycle 编排，无固定延时）。

拓扑
----
    dm_armx.launch.xml         机械臂 + ros2_control + move_group + RViz（普通节点）
    vision_nodes.launch.py     camera(普通) + detector(lifecycle) + vision_bridge(lifecycle)
    pick_place_nodes.launch.py MTC 门面(lifecycle) + 夹爪 server(lifecycle)
    pick_place_orchestrator    lifecycle，最后激活；跑完自行退出
    lifecycle_manager          唯一的管理器：

        PREFLIGHT  等非 lifecycle 依赖就绪
                     planning_scene:/get_planning_scene
                     action:/arm_controller/follow_joint_trajectory
                     action:/gripper_controller/follow_joint_trajectory
                     topic:/joint_states、topic:/camera_info
        ACTIVATING 按依赖顺序：
                     detector → vision_bridge → gripper_grasp_server
                     → mtc_tutorial → pick_place_orchestrator
        ACTIVE     编排器跑完 → 视为 terminal 收尾

为什么不再有 `TimerAction(period=30)`：启动顺序是**依赖关系**，不是时长。
管理器把"谁先谁后"写成配置，任何一项没就绪都会指名道姓报出来。

用法：
    ros2 launch dm_armx_visual_grasp pick_place_full.launch.py
    ros2 launch dm_armx_visual_grasp pick_place_full.launch.py execute:=false     # 只规划
    ros2 launch dm_armx_visual_grasp pick_place_full.launch.py shutdown_on_finish:=true
    ros2 launch dm_armx_visual_grasp pick_place_full.launch.py startup_timeout:=120.0

观察：
    ros2 lifecycle get /mtc_tutorial          # active [3]
    ros2 topic echo /lifecycle_manager/status  # latched：PREFLIGHT/ACTIVATING/ACTIVE/DONE
    ros2 topic echo /pick_place/state          # WAIT_TARGET/DISPATCHED/DONE

⚠️ 启动前确认没有别的 bringup 在跑（两个 controller_manager 会互相干扰）：
    ros2 node list | grep -c '^/controller_manager$'   # 必须是 1（或启动前为 0）
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource

from dm_armx_lifecycle.launch_utils import shutdown_once
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = os.path.join(
        get_package_share_directory('dm_armx_bringup'), 'launch', 'dm_armx.launch.xml')
    vision = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'launch', 'vision_nodes.launch.py')
    pick_place = os.path.join(
        get_package_share_directory('dm_armx_bringup'), 'launch', 'pick_place_nodes.launch.py')
    vis_params = os.path.join(
        get_package_share_directory('dm_armx_visual_grasp'), 'config', 'visual_grasp.yaml')
    manager_params = os.path.join(
        get_package_share_directory('dm_armx_lifecycle'), 'config', 'manager_params.yaml')

    execute = DeclareLaunchArgument(
        'execute', default_value='true',
        description='false = MTC 只规划不执行（不会动真机）')
    camera_index = DeclareLaunchArgument(
        'camera_index', default_value='4', description='USB 相机设备号')
    device_path = DeclareLaunchArgument(
        'device_path',
        default_value='/dev/v4l/by-id/usb-Generic_USB_Webcam_CN4700KU0001NP1110-video-index0',
        description='USB 相机的稳定路径（by-id）')
    startup_timeout = DeclareLaunchArgument(
        'startup_timeout', default_value='90.0',
        description='依赖就绪的总超时（s）。正常 7–10 s 就全绿，不会白等到这个值')
    target_timeout = DeclareLaunchArgument(
        'target_timeout', default_value='30.0',
        description='激活后等视觉目标稳定的超时（s）')
    shutdown_on_finish = DeclareLaunchArgument(
        'shutdown_on_finish', default_value='false',
        description='true = 抓完（编排器退出）后整条 launch 一起退出（CI / 无人值守用）')

    arm = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(bringup),
        launch_arguments={'serial_port': '/dev/dm_can'}.items(),
    )

    vision_nodes = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(vision),
        launch_arguments={
            'camera_index': LaunchConfiguration('camera_index'),
            'device_path': LaunchConfiguration('device_path'),
        }.items(),
    )

    pick_place_nodes = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pick_place),
        launch_arguments={'execute': LaunchConfiguration('execute')}.items(),
    )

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

    manager = Node(
        package='dm_armx_lifecycle',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        output='screen',
        parameters=[
            manager_params,
            {
                'startup_timeout': ParameterValue(
                    LaunchConfiguration('startup_timeout'), value_type=float),
                # 抓完（terminal 节点退出）后：true 让管理器逆序停掉整栈并退出
                'shutdown_on_terminal_exit': ParameterValue(
                    LaunchConfiguration('shutdown_on_finish'), value_type=bool),
            },
        ],
    )

    # 管理器退出 = 整条流程有结论（成功收工或启动失败），launch 跟着收
    shutdown_when_manager_done = RegisterEventHandler(
        OnProcessExit(
            target_action=manager,
            on_exit=[
                LogInfo(msg='lifecycle_manager 已退出 → 整条 launch 收工'),
                OpaqueFunction(function=shutdown_once('lifecycle_manager finished')),
            ],
        )
    )

    return LaunchDescription([
        execute, camera_index, device_path, startup_timeout, target_timeout, shutdown_on_finish,
        arm, vision_nodes, pick_place_nodes, orchestrator, manager,
        shutdown_when_manager_done,
    ])
