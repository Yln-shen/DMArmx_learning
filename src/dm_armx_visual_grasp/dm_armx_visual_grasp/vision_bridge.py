"""vision_bridge：把 /detector/cube_info 的像素结果换成 base_link 下的抓取点。

几何假设（Phase 1 决策 1/2）：
  - 方块平放在 z = 0 的桌面上，边长 cube_size，中心 z = cube_size / 2
  - 不做 PnP：像素射线与方块【顶面】(z = cube_size) 求交得到 x/y，输出 z = cube_size/2
    （顶面中心与立方体中心同 x/y；直接按 z=cube_size/2 求交会有约 5 mm 视差偏差）
  - yaw 用"沿边长方向再取一个像素点、两点都投到同一平面、求连线方向"，
    这样相机 11.2° 的倾斜和 roll 自动被吸收

只回答"方块在哪、朝哪"，不负责"夹爪怎么摆"。

生命周期（lifecycle 节点，不是普通节点）
----------------------------------------
    unconfigured --configure--> inactive --activate--> active
* configure 建发布端 + 静态 TF；
* **activate 才订阅** camera_info / cube_info —— 被 deactivate 后不再消费数据、
  不再输出，管理器因此可以"先确认相机和检测在出数据，再放行视觉桥"。
直接 `ros2 run` 起来会停在 unconfigured，需要 lifecycle_manager 或手动：
    ros2 lifecycle set /vision_bridge configure && ros2 lifecycle set /vision_bridge activate
"""

import math

import cv2
import numpy as np
import rclpy
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped, Point, TransformStamped
from sensor_msgs.msg import CameraInfo
from visualization_msgs.msg import Marker
import tf2_ros

from dm_armx_interfaces.msg import CubesMsg


def quat_to_matrix(x, y, z, w):
    """xyzw 四元数 → 3x3 旋转矩阵（自己做，避免为一次换算引入额外依赖）。"""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        raise ValueError('四元数模长为 0')
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R):
    """3x3 旋转矩阵 → xyzw 四元数（发布静态 TF 用）。"""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


class VisionBridge(LifecycleNode):
    """视觉桥（lifecycle 节点）。

        unconfigured --configure--> inactive --activate--> active

    * configure：读参数、建发布端（target / marker）、发静态 TF；
    * activate ：才订阅 camera_info / cube_info —— inactive 时不消费数据、不输出，
      这样"节点在跑"和"节点在干活"是两件事，管理器可以按顺序放行；
    * deactivate：退订阅、停 1 Hz Marker 重发；
    * cleanup：销毁发布端、清掉内参与 Marker。
    """

    def __init__(self):
        super().__init__('vision_bridge')

        # 参数在 __init__ 里声明：这样 `ros2 param list` 在 configure 之前就能看到
        self.declare_parameter('cube_size', 0.03)
        self.declare_parameter('he_translation', [0.0, 0.0, 0.0])
        self.declare_parameter('he_quaternion', [0.0, 0.0, 0.0, 1.0])
        # 方块 Marker 的默认位置（相机没检测到时显示它）
        self.declare_parameter('cube_marker_xyz', [-0.044, -0.318, 0.015])
        self.declare_parameter('cube_topic', '/detector/cube_info')
        self.declare_parameter('camera_info_topic', '/camera_info')
        self.declare_parameter('target_topic', '/vision/target')
        self.declare_parameter('ray_len_min', 0.30)
        self.declare_parameter('ray_len_max', 1.20)
        self.declare_parameter('max_xy_radius', 0.75)
        # yaw 取第二个像素点时沿边方向的步长（像素）
        self.declare_parameter('yaw_step_px', 10.0)

        self.cube_size = 0.0
        self.t_he = np.zeros(3)
        self.R_he = np.eye(3)
        self.K = None
        self.D = None
        self._warned_no_info = False
        self._info_ready = False

        self._pub = None
        self._marker_pub = None
        self._camera_markers = []
        self._cube_marker = None
        self._sub_info = None
        self._sub_cubes = None
        self._marker_timer = None

        # 静态 TF 广播器只建一次（configure/cleanup 循环里不重复创建发布端）
        self._static_tf = tf2_ros.StaticTransformBroadcaster(self)
        self.get_logger().info(
            'vision_bridge 已创建（unconfigured）：等 lifecycle_manager 或 '
            '`ros2 lifecycle set /vision_bridge configure`')

    # ---------------- lifecycle ----------------
    def on_configure(self, _state):
        self.cube_size = float(self.get_parameter('cube_size').value)

        t = self.get_parameter('he_translation').value
        q = self.get_parameter('he_quaternion').value
        self.t_he = np.array(t, dtype=np.float64)
        # 相机系 = optical frame（x 右、y 下、z 前），与 CameraInfo 一致
        self.R_he = quat_to_matrix(*[float(v) for v in q])

        self._pub = self.create_publisher(
            PoseStamped, self.get_parameter('target_topic').value, 10)
        self._setup_markers()
        self._publish_camera_tf()

        self.get_logger().info(
            f'configure 完成: cube_size={self.cube_size:.3f} '
            f'z_plane={0.5 * self.cube_size:.4f} '
            f't_he={self.t_he.round(4).tolist()}')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, _state):
        self._sub_info = self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            self._on_camera_info, qos_profile_sensor_data)
        self._sub_cubes = self.create_subscription(
            CubesMsg, self.get_parameter('cube_topic').value,
            self._on_cubes, qos_profile_sensor_data)

        self._republish_markers()
        # 1 Hz 重发：后开的 RViz 用默认 volatile 订阅也能收到
        self._marker_timer = self.create_timer(1.0, self._republish_markers)
        self.get_logger().info('activate 完成: 开始消费 camera_info / cube_info')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, _state):
        if self._marker_timer is not None:
            self.destroy_timer(self._marker_timer)
            self._marker_timer = None
        if self._sub_info is not None:
            self.destroy_subscription(self._sub_info)
            self._sub_info = None
        if self._sub_cubes is not None:
            self.destroy_subscription(self._sub_cubes)
            self._sub_cubes = None
        self.get_logger().info('deactivate 完成: 停止消费检测结果')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, _state):
        if self._pub is not None:
            self.destroy_publisher(self._pub)
            self._pub = None
        if self._marker_pub is not None:
            self.destroy_publisher(self._marker_pub)
            self._marker_pub = None
        self._camera_markers = []
        self._cube_marker = None
        self.K = None
        self.D = None
        self._info_ready = False
        self.get_logger().info('cleanup 完成')
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, _state):
        return TransitionCallbackReturn.SUCCESS

    # ---------------- 相机可视化 ----------------
    def _publish_camera_tf(self):
        """base_link → camera_optical_frame（静态 TF，RViz 的 TF 显示可见）。"""
        x, y, z, w = matrix_to_quat(self.R_he)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'camera_optical_frame'
        tf.transform.translation.x = float(self.t_he[0])
        tf.transform.translation.y = float(self.t_he[1])
        tf.transform.translation.z = float(self.t_he[2])
        tf.transform.rotation.x = float(x)
        tf.transform.rotation.y = float(y)
        tf.transform.rotation.z = float(z)
        tf.transform.rotation.w = float(w)
        self._static_tf.sendTransform(tf)
        self.get_logger().info(
            '已发布静态 TF base_link → camera_optical_frame '
            f'({self.t_he.round(3).tolist()})')

    def _setup_markers(self):
        """建 Marker 发布端和三个 Marker 对象（发布与定时器留给 on_activate）。"""
        depth = 0.18          # 视锥长度（m），只为示意朝向，不是真实靶面
        half_w = depth * math.tan(math.radians(30.0))
        half_h = half_w * 0.75

        # 相机系下的点：光轴为 +Z，x 右、y 下
        corners = [
            np.array([-half_w, -half_h, depth]),
            np.array([half_w, -half_h, depth]),
            np.array([half_w, half_h, depth]),
            np.array([-half_w, half_h, depth]),
        ]
        apex = np.zeros(3)

        def to_base(p_cam):
            return self.t_he + self.R_he @ p_cam

        pts = []
        for c in corners:                      # 顶点 → 四角
            pts.append((to_base(apex), to_base(c)))
        for i in range(4):                     # 底边矩形
            pts.append((to_base(corners[i]), to_base(corners[(i + 1) % 4])))

        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'camera'
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.scale.x = 0.004
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.6, 0.0, 0.9
        for a, b in pts:
            marker.points.append(Point(x=float(a[0]), y=float(a[1]), z=float(a[2])))
            marker.points.append(Point(x=float(b[0]), y=float(b[1]), z=float(b[2])))

        text = Marker()
        text.header = marker.header
        text.ns = 'camera'
        text.id = 1
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = float(self.t_he[0])
        text.pose.position.y = float(self.t_he[1])
        text.pose.position.z = float(self.t_he[2] + 0.05)
        text.scale.z = 0.025
        text.color.r = text.color.g = text.color.b = 1.0
        text.color.a = 0.9
        text.text = 'camera'

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._marker_pub = self.create_publisher(Marker, '~/camera_marker', latched)

        # 方块 Marker：有检测就跟随检测位置，没有就停在 cube_marker_xyz 参数（默认原抓取点）
        cube = Marker()
        cube.header.frame_id = 'base_link'
        cube.header.stamp = self.get_clock().now().to_msg()
        cube.ns = 'cube'
        cube.id = 2
        cube.type = Marker.CUBE
        cube.action = Marker.ADD
        cube.scale.x = cube.scale.y = cube.scale.z = float(self.cube_size)
        cube.color.r, cube.color.g, cube.color.b, cube.color.a = 0.0, 0.8, 1.0, 0.85
        p = self.get_parameter('cube_marker_xyz').value
        cube.pose.position.x, cube.pose.position.y, cube.pose.position.z = map(float, p)
        cube.pose.orientation.w = 1.0
        self._cube_marker = cube

        self._camera_markers = [marker, text]

    def _update_cube_marker(self, x, y, z, yaw):
        m = self._cube_marker
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.z = float(math.sin(0.5 * yaw))
        m.pose.orientation.w = float(math.cos(0.5 * yaw))

    def _republish_markers(self):
        for m in self._camera_markers:
            m.header.stamp = self.get_clock().now().to_msg()
            self._marker_pub.publish(m)
        self._cube_marker.header.stamp = self.get_clock().now().to_msg()
        self._marker_pub.publish(self._cube_marker)

    # ---------------- 回调 ----------------
    def _on_camera_info(self, msg: CameraInfo):
        k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if k[0, 0] < 1e-6:
            # usb_camera 没传 camera_info_url 时 K 是全零，静默算会得到 NaN
            if not self._warned_no_info:
                self._warned_no_info = True
                self.get_logger().error(
                    '收到的 /camera_info 内参全为 0：启动 usb_camera 时必须给 '
                    'camera_info_url（指向 ost.yaml），否则无法换算')
            return
        self.K = k
        d = np.array(msg.d, dtype=np.float64)
        self.D = d if d.size > 0 else None
        if not self._info_ready:
            self._info_ready = True
            self.get_logger().info(
                f'内参就绪: fx={k[0, 0]:.2f} fy={k[1, 1]:.2f} '
                f'cx={k[0, 2]:.2f} cy={k[1, 2]:.2f} {msg.width}x{msg.height}')

    def _on_cubes(self, msg: CubesMsg):
        if self.K is None:
            self.get_logger().warning('还没有有效的 camera_info，跳过本帧',
                                      throttle_duration_sec=2.0)
            return

        best = None
        best_area = 0.0
        rejected = 0
        for c in msg.cubes:
            area = float(c.width) * float(c.length)
            if area <= best_area:
                continue
            hit = self._solve(c)
            if hit is None:
                rejected += 1
                continue
            xy, yaw = hit
            best = (xy, yaw)
            best_area = area

        if best is None:
            self.get_logger().debug(
                f'本帧无可用目标: 候选 {len(msg.cubes)} 个，被护栏丢弃 {rejected} 个')
            return

        (x, y), yaw = best
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.pose.position.x = float(x)
        out.pose.position.y = float(y)
        out.pose.position.z = 0.5 * self.cube_size
        # 只承载绕 Z 的 yaw
        out.pose.orientation.z = math.sin(0.5 * yaw)
        out.pose.orientation.w = math.cos(0.5 * yaw)
        self._pub.publish(out)
        self._update_cube_marker(x, y, 0.5 * self.cube_size, yaw)

    # ---------------- 几何 ----------------
    def _pixel_to_base(self, u, v):
        """像素 → base 系射线与方块【顶面】的交点(x,y)；不可用时返回 None。

        为什么打顶面而不是中心高度 z=size/2：
        检测到的轮廓是方块顶面（z = cube_size），不是它的几何中心。相机光轴
        与竖直方向差约 11°，按 z=size/2 求交会把顶面像素当成中心像素，产生
        约 5 mm 的系统横向偏差（离线仿真实测）；按顶面求交后误差 ≈ 0.1 mm。
        顶面中心的 x/y 与立方体中心的 x/y 相同，所以只需把输出 z 取 size/2。
        """
        if self.D is not None:
            und = cv2.undistortPoints(
                np.array([[[u, v]]], dtype=np.float64), self.K, self.D)
            xn, yn = float(und[0, 0, 0]), float(und[0, 0, 1])
        else:
            fx, fy = self.K[0, 0], self.K[1, 1]
            cx, cy = self.K[0, 2], self.K[1, 2]
            xn, yn = (u - cx) / fx, (v - cy) / fy

        d_cam = np.array([xn, yn, 1.0], dtype=np.float64)
        d_cam /= np.linalg.norm(d_cam)

        d = self.R_he @ d_cam
        if d[2] > -1e-6:          # 射线朝上/水平，摄像机没朝下
            return None

        z_plane = self.cube_size   # 顶面高度
        s = (z_plane - self.t_he[2]) / d[2]
        if s < float(self.get_parameter('ray_len_min').value) or \
           s > float(self.get_parameter('ray_len_max').value):
            return None

        p = self.t_he + s * d
        if math.hypot(p[0], p[1]) > float(self.get_parameter('max_xy_radius').value):
            return None
        return p

    def _solve(self, cube):
        p1 = self._pixel_to_base(float(cube.cx), float(cube.cy))
        if p1 is None:
            return None

        # 沿外接矩形的边方向再取一个像素点，投到同一平面，用两点连线定 yaw
        th = math.radians(float(cube.angle))
        step = float(self.get_parameter('yaw_step_px').value)
        p2 = self._pixel_to_base(
            float(cube.cx) + step * math.cos(th),
            float(cube.cy) + step * math.sin(th))
        if p2 is None:
            return None

        dx, dy = p2[0] - p1[0], p2[1] - p1[1]
        if math.hypot(dx, dy) < 1e-6:     # 两点退化，solver 角度不可信
            return None
        yaw = math.atan2(dy, dx)

        # 方块 90° 对称：折到 [-45°, 45°)
        yaw = (yaw + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0
        return (p1[0], p1[1]), yaw


def main(args=None):
    rclpy.init(args=args)
    node = VisionBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
