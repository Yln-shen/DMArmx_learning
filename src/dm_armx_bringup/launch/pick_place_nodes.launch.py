"""MTC 服务端 + 夹爪 action server 的**节点定义**（不含 lifecycle_manager）。

为什么单独拆出来：
  `pick_place_demo.launch.py`（单独跑臂 + MTC）和 `pick_place_full.launch.py`（整条链路）
  都要这两个节点，但托管它们的管理器范围不同：前者只需要管夹爪/MTC，后者要把视觉链路
  也一起管进来。管理器只能有一个，所以这里只放"节点"，由上层 launch 决定谁来管。

当前生命周期状态：
  mtc_tutorial          LifecycleNode 门面（一个进程里还有普通节点 mtc_node 跑 MTC 本体）；
                        activate 时才创建 /pick_place/run
  gripper_grasp_server  LifecycleNode（activate 后才创建 action server）

⚠️ mtc_tutorial 进程里有两个节点（mtc_node + mtc_tutorial），所以 launch 里**不能**
   给这个 Node 加 name=：__node 重映射会让两个节点抢同一个名字。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # DM_Armx 自己的 MoveIt 配置（目录 src/dm_armx_config 的包名是 dm_armx_config）
    moveit_config = MoveItConfigsBuilder("DM_Armx", package_name="dm_armx_config").to_dict()

    # 所有可调参数都在这里（坐标 / 力 / 高度 / 速度缩放 / execute）
    mtc_params = os.path.join(
        get_package_share_directory("dm_armx_config"), "config", "mtc_params.yaml"
    )

    declare_execute = DeclareLaunchArgument(
        "execute",
        default_value="false",
        description="false=只规划（默认）；true=按 stage 顺序真正执行（会驱动真机）",
    )
    declare_dry_run = DeclareLaunchArgument(
        "dry_run",
        default_value="false",
        description="true=打印每段但不真动（配合 execute:=true 用来空跑验证）",
    )

    # 不要传 name=：见文件头说明（进程内两个节点）
    mtc_node = Node(
        package="dm_armx_commander",
        executable="mtc_tutorial",
        output="screen",
        parameters=[
            moveit_config,
            mtc_params,
            {"execute": LaunchConfiguration("execute"),
             "dry_run": LaunchConfiguration("dry_run")},
        ],
    )

    # 夹爪力控抓取 action server（参数同样来自 mtc_params.yaml）
    # lifecycle 节点：先 configure 建发布端/客户端，activate 才创建 action server
    gripper_server = LifecycleNode(
        package="dm_armx_commander",
        executable="gripper_grasp_server",
        name="gripper_grasp_server",
        namespace="",
        output="screen",
        parameters=[mtc_params],
    )

    return LaunchDescription([declare_execute, declare_dry_run, mtc_node, gripper_server])
