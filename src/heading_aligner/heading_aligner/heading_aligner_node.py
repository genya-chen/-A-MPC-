#!/usr/bin/env python3
"""
初始航向对齐节点
对应论文 Section 2.4，公式 (19)~(20)

在 MPC 跟踪开始前，检测机器人初始航向与路径起点航向的偏差。
若偏差超过阈值 epsilon_theta，则原地旋转修正，再启动 MPC。

状态机：
  IDLE       → 等待路径
  ALIGNING   → 原地旋转对齐航向
  DONE       → 对齐完成，发布信号给 MPC
"""
import rclpy
from rclpy.node import Node
import numpy as np
import math

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class HeadingAlignerNode(Node):
    def __init__(self):
        super().__init__('heading_aligner_node')

        # 参数，对应论文公式(19)(20)
        self.declare_parameter('epsilon_theta', 0.1)   # 航向误差阈值 (rad)
        self.declare_parameter('omega_align', 0.3)     # 对齐旋转角速度 (rad/s)
        self.declare_parameter('control_rate', 20.0)   # 控制频率 (Hz)

        self.eps_theta   = self.get_parameter('epsilon_theta').value
        self.omega_align = self.get_parameter('omega_align').value
        rate             = self.get_parameter('control_rate').value

        # 状态机
        self.state        = 'IDLE'
        self.current_yaw  = 0.0
        self.target_yaw   = None

        # 发布者
        self.cmd_pub   = self.create_publisher(Twist, '/cmd_vel', 10)
        self.done_pub  = self.create_publisher(Bool, '/heading_aligned', 10)

        # 订阅者
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Path, '/reference_path', self.path_callback, 10)

        # 控制定时器
        self.timer = self.create_timer(1.0 / rate, self.control_loop)

        self.get_logger().info(
            f'HeadingAlignerNode started. eps_theta={self.eps_theta} rad'
        )

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny, cosy)

    def path_callback(self, msg: Path):
        """接收路径，提取起点航向角作为对齐目标"""
        if len(msg.poses) < 1:
            return

        # 取路径起点的航向角，对应论文公式(19)
        q = msg.poses[0].pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.target_yaw = math.atan2(siny, cosy)

        # 计算初始航向误差 δθ，对应论文公式(19)
        delta_theta = self._angle_diff(self.target_yaw, self.current_yaw)

        if abs(delta_theta) > self.eps_theta:
            self.state = 'ALIGNING'
            self.get_logger().info(
                f'Heading misaligned: delta_theta={math.degrees(delta_theta):.1f} deg. Aligning...'
            )
        else:
            self.state = 'DONE'
            self.get_logger().info('Heading already aligned. Starting MPC.')
            self._publish_done()

    def _angle_diff(self, target, current):
        """计算角度差，归一化到 [-pi, pi]，对应论文公式(20)"""
        diff = target - current
        return math.atan2(math.sin(diff), math.cos(diff))

    def control_loop(self):
        if self.state != 'ALIGNING' or self.target_yaw is None:
            return

        delta_theta = self._angle_diff(self.target_yaw, self.current_yaw)

        if abs(delta_theta) <= self.eps_theta:
            # 对齐完成
            self._stop_robot()
            self.state = 'DONE'
            self.get_logger().info('Heading alignment complete.')
            self._publish_done()
            return

        # 原地旋转，对应论文公式(20)：u = [0, sign(δθ)·ω_align]
        cmd = Twist()
        cmd.linear.x  = 0.0
        cmd.angular.z = math.copysign(self.omega_align, delta_theta)
        self.cmd_pub.publish(cmd)

    def _stop_robot(self):
        self.cmd_pub.publish(Twist())

    def _publish_done(self):
        """持续发布对齐完成信号，确保 MPC 节点收到"""
        msg = Bool()
        msg.data = True
        # 连发3次，间隔0.1s，避免订阅者还未连接
        for _ in range(3):
            self.done_pub.publish(msg)
        # 同时改用定时器持续发布，直到有人订阅
        self._done_timer = self.create_timer(0.5, self._keep_publishing_done)

    def _keep_publishing_done(self):
        if self.done_pub.get_subscription_count() > 0:
            msg = Bool()
            msg.data = True
            self.done_pub.publish(msg)
            self._done_timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = HeadingAlignerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
