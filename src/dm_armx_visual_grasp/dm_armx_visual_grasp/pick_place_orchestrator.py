"""pick_place_orchestrator：等视觉目标稳定，然后触发一次 MTC pick&place。

为什么稳定判定放在这里而不是 bridge：
  bridge 只管"每帧算一个点"，保持无状态；"什么时候可以抓"是流程决策。

为什么 cube_size 取 2*z：
  bridge 按 z = cube_size/2 算目标点，所以 2*z 恒等于尺寸，不引入第二个参数源
  （改了 bridge 的 cube_size 也不会和这里不一致）。
"""

import math
import sys
from collections import deque

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped

from dm_armx_interfaces.srv import PickPlace


def yaw_mean(yaws):
    """方块 90° 对称：yaw 与 yaw±k·90° 等价，不能在实数轴上直接平均。

    用 4θ 的圆周平均（周期 π/2 映射回 2π），结果落在 [-45°, 45°)。
    否则 -45.5° 与 +44.5° 这两个等价解会被平均成 0°（错 45°）。
    """
    s = sum(math.sin(4.0 * y) for y in yaws)
    c = sum(math.cos(4.0 * y) for y in yaws)
    return 0.25 * math.atan2(s, c)


def yaw_dev(y, m):
    """相对均值 m 的等价类内偏差（弧度）。"""
    d = (4.0 * (y - m) + math.pi) % (2.0 * math.pi) - math.pi
    return abs(d) * 0.25


class PickPlaceOrchestrator(Node):
    def __init__(self):
        super().__init__('pick_place_orchestrator')

        self.stable_frames = int(self.declare_parameter('stable_frames', 5).value)
        self.pos_tol = float(self.declare_parameter('stable_pos_tol', 0.005).value)
        self.yaw_tol = float(self.declare_parameter('stable_yaw_tol', 0.087).value)
        self.wait_timeout = float(self.declare_parameter('wait_timeout', 10.0).value)
        self.service_wait = float(self.declare_parameter('service_wait', 120.0).value)
        self.target_topic = self.declare_parameter('target_topic', '/vision/target').value
        self.service_name = self.declare_parameter('service_name', '/pick_place/run').value

        self.samples = deque(maxlen=self.stable_frames)
        self.triggered = False
        self.exit_code = 1

        self.client = self.create_client(PickPlace, self.service_name)
        self.create_subscription(PoseStamped, self.target_topic, self._on_target, 10)

        self.start = self.get_clock().now()
        self.create_timer(0.2, self._check_timeout)

        self.get_logger().info(
            f'等待目标稳定: {self.target_topic} '
            f'(frames={self.stable_frames}, pos_tol={self.pos_tol * 1000:.0f}mm, '
            f'yaw_tol={math.degrees(self.yaw_tol):.0f}°, timeout={self.wait_timeout:.0f}s)')

    # ---------------- 目标流 ----------------
    def _on_target(self, msg: PoseStamped):
        if self.triggered:
            return

        q = msg.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        self.samples.append(
            (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, yaw))

        if len(self.samples) < self.stable_frames:
            return

        xs = [s[0] for s in self.samples]
        ys = [s[1] for s in self.samples]
        zs = [s[2] for s in self.samples]
        yaws = [s[3] for s in self.samples]

        m_yaw = yaw_mean(yaws)
        pos_spread = max(max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
        yaw_spread = max(yaw_dev(y, m_yaw) for y in yaws)
        if pos_spread > self.pos_tol or yaw_spread > self.yaw_tol:
            self.get_logger().info(
                f'散布过大: pos={pos_spread * 1000:.1f}mm '
                f'yaw={math.degrees(yaw_spread):.1f}° '
                f'(阈值 {self.pos_tol * 1000:.0f}mm / {math.degrees(self.yaw_tol):.0f}°)',
                throttle_duration_sec=1.0)
            return

        self._trigger(msg.header.stamp,
                      [sum(xs) / len(xs), sum(ys) / len(ys), sum(zs) / len(zs), m_yaw])

    def _trigger(self, stamp, mean):
        self.triggered = True
        x, y, z, yaw = mean
        cube_size = 2.0 * z          # 见模块注释
        self.get_logger().info(
            f'目标稳定: ({x:.4f}, {y:.4f}, {z:.4f}) yaw={math.degrees(yaw):.1f}° '
            f'cube_size={cube_size:.4f} → 调用 {self.service_name}')

        if not self.client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f'服务 {self.service_name} 不可用')
            self._finish(1)
            return

        req = PickPlace.Request()
        req.target.header.stamp = stamp
        req.target.header.frame_id = 'base_link'
        req.target.pose.position.x = float(x)
        req.target.pose.position.y = float(y)
        req.target.pose.position.z = float(z)
        req.target.pose.orientation.z = math.sin(0.5 * yaw)
        req.target.pose.orientation.w = math.cos(0.5 * yaw)
        req.cube_size = float(cube_size)

        self.future = self.client.call_async(req)
        self.future.add_done_callback(self._on_result)

    def _on_result(self, future):
        try:
            res = future.result()
        except Exception as e:                       # noqa: BLE001
            self.get_logger().error(f'服务调用异常: {e}')
            self._finish(1)
            return

        if res.success:
            self.get_logger().info(f'MTC 返回成功: {res.message}')
            self._finish(0)
        else:
            self.get_logger().error(f'MTC 返回失败: {res.message}')
            self._finish(1)

    # ---------------- 超时 ----------------
    def _check_timeout(self):
        if self.triggered:
            return
        elapsed = (self.get_clock().now() - self.start).nanoseconds * 1e-9
        if elapsed < self.wait_timeout:
            return
        self.get_logger().error(
            f'{self.wait_timeout:.1f}s 内没有稳定的可视目标（收到 {len(self.samples)} 帧），退出')
        self._finish(1)

    def _finish(self, code):
        self.exit_code = code
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceOrchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
