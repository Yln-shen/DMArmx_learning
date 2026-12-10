"""move_group 场景功能性探针：`/get_planning_scene` 真的能返回机器人状态吗？

为什么不能只判"服务在"：
  move_group 的 `get_planning_scene` 服务由 PlanningSceneMonitor 创建，创建时机
  早于"它已经收到 /joint_states"。只判服务存在会把启动判早，而 MTC 的
  CurrentState 阶段拿不到场景会**直接失败且不重试**。

为什么放在单独模块：
  `readiness.py` 保持与 MoveIt 无关，这个文件按需 import moveit_msgs（懒加载），
  让不用 MoveIt 的节点也能复用 readiness。
"""

from __future__ import annotations

from dm_armx_lifecycle.readiness import FunctionalProbe


def make_planning_scene_probe(node, service_name: str) -> FunctionalProbe:
    # 懒 import：只有真正配置了 planning_scene 探针时才需要 moveit_msgs
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene

    def make_request():
        """只要场景设置 + 机器人状态，别把整张 octomap 拉回来。"""
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.SCENE_SETTINGS |
                                     PlanningSceneComponents.ROBOT_STATE)
        return req

    def validate(response):
        scene = response.scene
        if len(scene.robot_state.joint_state.name) == 0:
            return False, 'move_group 返回的场景里没有机器人状态'
        return True, ''

    return FunctionalProbe(
        node, service_name, GetPlanningScene, make_request, validate,
        hint='move_group 没起 / 规划场景没初始化')
