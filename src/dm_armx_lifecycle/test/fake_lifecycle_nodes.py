"""测试用假 lifecycle 节点：验收 lifecycle_manager 的顺序激活 / 降级 / 逆序停止。

用法（一个进程一个节点，方便单独 kill -9 测降级）：

    python3 test/fake_lifecycle_nodes.py fake_a --delay=0.3
    python3 test/fake_lifecycle_nodes.py fake_b
    python3 test/fake_lifecycle_nodes.py fake_c

不传名字时默认起 fake_a/fake_b/fake_c 三个节点（同进程，只用于看顺序）。
"""

import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn


class FakeNode(LifecycleNode):
    def __init__(self, name: str, delay: float):
        super().__init__(name)
        self._delay = delay
        self.get_logger().info(f'{name} 已创建（configure 延时 {delay:.1f}s）')

    def _sleep(self):
        if self._delay > 0.0:
            time.sleep(self._delay)

    # 每个回调都显式打日志：验收脚本靠日志判断顺序
    def on_configure(self, _state):
        self._sleep()
        self.get_logger().info('configure 完成')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, _state):
        self._sleep()
        self.get_logger().info('activate 完成')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, _state):
        self.get_logger().info('deactivate 完成')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, _state):
        self.get_logger().info('cleanup 完成')
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, _state):
        self.get_logger().info('shutdown')
        return TransitionCallbackReturn.SUCCESS


def main():
    names = []
    delay = 0.0
    for arg in sys.argv[1:]:
        if arg.startswith('--delay='):
            delay = float(arg.split('=', 1)[1])
        else:
            names.append(arg)
    if not names:
        names = ['fake_a', 'fake_b', 'fake_c']

    rclpy.init()
    nodes = [FakeNode(name, delay) for name in names]
    executor = MultiThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for node in nodes:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
