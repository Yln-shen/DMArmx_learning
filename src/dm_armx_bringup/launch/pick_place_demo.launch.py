import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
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
    gripper_server = Node(
        package="dm_armx_commander",
        executable="gripper_grasp_server",
        output="screen",
        parameters=[mtc_params],
    )

    return LaunchDescription([declare_execute, declare_dry_run, mtc_node, gripper_server])
