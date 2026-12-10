"""launch 侧的小工具（给 launch 文件 import 用）。"""

from launch.actions import EmitEvent, OpaqueFunction
from launch.events import Shutdown

_emitted = False


def shutdown_once(reason: str):
    """返回一个 OpaqueFunction：同一次 launch 进程内只发一次 Shutdown 事件。

    为什么必须幂等：`launch_ros` 在 launch 上下文里注册了
    `OnShutdown -> ros_adapter.shutdown()`；第二次触发会抛
    `Cannot shutdown a ROS adapter that is not running`，把整条 launch 的退出码
    从 0 变成 1（实测：管理器正常收工后，收尾阶段 usb_camera 退出又触发了一次
    相机退出处理器）。

    用法：
        on_exit=[LogInfo(msg='...'), OpaqueFunction(function=shutdown_once('...'))]
    """
    def _fn(context, *args, **kwargs):
        global _emitted
        if _emitted:
            return []
        _emitted = True
        return [EmitEvent(event=Shutdown(reason=reason))]

    return _fn
