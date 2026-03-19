#!/usr/bin/env python3
"""
M-MPC 控制器 ROS2 节点
订阅: /odom (nav_msgs/Odometry)
     /reference_path (nav_msgs/Path)
发布: /cmd_vel (geometry_msgs/Twist)
"""
import rclpy
from rclpy.node import Node
import numpy as np
import math

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import Bool, ColorRGBA
from visualization_msgs.msg import Marker

from .mpc_solver import MMPCSolver


class MPCControllerNode(Node):
    def __init__(self):
        super().__init__('mpc_controller_node')

        # 参数声明，对应论文 Table 1
        self.declare_parameter('Np', 20)
        self.declare_parameter('Nc', 2)
        self.declare_parameter('T', 0.05)
        self.declare_parameter('Q', [10.0, 10.0, 1.0])
        self.declare_parameter('R', [0.1, 0.1])
        self.declare_parameter('v_max', 1.2)
        self.declare_parameter('v_min', 0.0)
        self.declare_parameter('omega_max', 1.2)
        self.declare_parameter('omega_min', -1.2)
        self.declare_parameter('goal_tolerance', 0.15)

        Np        = self.get_parameter('Np').value
        Nc        = self.get_parameter('Nc').value
        T         = self.get_parameter('T').value
        Q         = self.get_parameter('Q').value
        R         = self.get_parameter('R').value
        v_max     = self.get_parameter('v_max').value
        v_min     = self.get_parameter('v_min').value
        omega_max = self.get_parameter('omega_max').value
        omega_min = self.get_parameter('omega_min').value
        self.goal_tol = self.get_parameter('goal_tolerance').value

        # 初始化 MPC 求解器
        self.mpc = MMPCSolver(
            Np=Np, Nc=Nc, T=T, Q=Q, R=R,
            v_max=v_max, v_min=v_min,
            omega_max=omega_max, omega_min=omega_min,
        )
        self.Np = Np

        # 状态
        self.current_state   = np.zeros(3)   # [x, y, theta]
        self.ref_path        = None          # (N, 3) array
        self.path_index      = 0             # 当前跟踪的路径点索引
        self.is_running      = False
        self.heading_aligned = False         # 等待航向对齐完成

        # 发布者
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.traj_pub = self.create_publisher(Marker, '/robot_trajectory', 10)

        # 轨迹记录
        self.traj_points = []   # list of (x, y)

        # path_topic 参数，支持切换3种路径
        self.declare_parameter('path_topic', '/reference_path')
        path_topic = self.get_parameter('path_topic').value

        # 订阅者
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Path, path_topic, self.path_callback, 10)
        self.create_subscription(Bool, '/heading_aligned', self.aligned_callback, 10)
        self.get_logger().info(f'Path topic: {path_topic}')

        # 控制定时器，周期 = T
        self.timer = self.create_timer(T, self.control_loop)

        self.get_logger().info(f'MPCControllerNode started. Np={Np}, Nc={Nc}, T={T}s')

    def odom_callback(self, msg: Odometry):
        """更新机器人当前位姿"""
        self.current_state[0] = msg.pose.pose.position.x
        self.current_state[1] = msg.pose.pose.position.y

        # 四元数转欧拉角
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_state[2] = math.atan2(siny_cosp, cosy_cosp)

        # 记录轨迹点（每次 odom 更新都追加）
        x = self.current_state[0]
        y = self.current_state[1]
        if (not self.traj_points or
                abs(x - self.traj_points[-1][0]) > 0.02 or
                abs(y - self.traj_points[-1][1]) > 0.02):
            self.traj_points.append((x, y))
            self._publish_trajectory()

    def _publish_trajectory(self):
        """发布轨迹 Marker（LINE_STRIP）到 /robot_trajectory"""
        if len(self.traj_points) < 2:
            return
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'robot_trajectory'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05          # 线宽 5cm
        marker.color.r = 0.0
        marker.color.g = 0.8
        marker.color.b = 1.0
        marker.color.a = 1.0
        marker.pose.orientation.w = 1.0
        for (x, y) in self.traj_points:
            p = Point()
            p.x = x
            p.y = y
            p.z = 0.05
            marker.points.append(p)
        self.traj_pub.publish(marker)

    def aligned_callback(self, msg: Bool):
        """航向对齐完成信号"""
        if msg.data and not self.heading_aligned:
            self.heading_aligned = True
            self.get_logger().info('Heading aligned. MPC control enabled.')
            # 如果路径已经收到，立即开始跟踪
            if self.ref_path is not None:
                self.is_running = True

    def path_callback(self, msg: Path):
        """接收参考路径"""
        if len(msg.poses) < 2:
            return

        pts = []
        for pose in msg.poses:
            x = pose.pose.position.x
            y = pose.pose.position.y
            q = pose.pose.orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            theta = math.atan2(siny, cosy)
            pts.append([x, y, theta])

        self.ref_path   = np.array(pts)
        self.path_index = 0
        self.heading_aligned = False  # 新路径到来，重置对齐状态
        self.is_running = False
        self.traj_points = []         # 清空历史轨迹
        self.get_logger().info(f'New path received: {len(pts)} points. Waiting for heading alignment...')

    def _find_nearest_index(self):
        """找到路径上距当前位置最近的点索引"""
        if self.ref_path is None:
            return 0
        dists = np.linalg.norm(
            self.ref_path[:, :2] - self.current_state[:2], axis=1
        )
        return int(np.argmin(dists))

    def _get_ref_traj(self, start=None):
        """
        提取从当前位置起的 Np 个参考点
        对应论文公式(33) 多参考点策略
        """
        n = len(self.ref_path)
        if start is None:
            start = self._find_nearest_index()
        self.path_index = start

        ref = np.zeros((self.Np, 3))
        for i in range(self.Np):
            idx = min(start + i, n - 1)
            ref[i] = self.ref_path[idx]
        return ref

    def _check_goal_reached(self):
        """检查是否到达终点"""
        if self.ref_path is None:
            return False
        goal = self.ref_path[-1, :2]
        dist = np.linalg.norm(self.current_state[:2] - goal)
        self.get_logger().info(
            f'dist_to_goal={dist:.3f}m robot=({self.current_state[0]:.2f},{self.current_state[1]:.2f}) goal=({goal[0]:.2f},{goal[1]:.2f})',
            throttle_duration_sec=1.0
        )
        return dist < self.goal_tol

    def control_loop(self):
        """MPC 控制主循环"""
        if not self.is_running or self.ref_path is None:
            return

        # 检查是否到达终点
        if self._check_goal_reached():
            self._stop_robot()
            self.is_running = False
            self.get_logger().info('Goal reached!')
            return

        # 检查机器人是否严重偏离路径（最近点距离 > 3m）
        nearest = self._find_nearest_index()
        nearest_dist = np.linalg.norm(
            self.ref_path[nearest, :2] - self.current_state[:2])
        if nearest_dist > 3.0:
            self._stop_robot()
            self.is_running = False
            self.get_logger().warn(
                f'Robot too far from path ({nearest_dist:.2f}m). '
                f'robot=({self.current_state[0]:.2f},{self.current_state[1]:.2f}). '
                f'Please reset and re-plan.')
            return

        # 获取参考轨迹
        ref_traj = self._get_ref_traj(nearest)

        # 求解 MPC
        v, omega = self.mpc.solve(self.current_state, ref_traj)

        # 发布控制指令
        cmd = Twist()
        cmd.linear.x  = float(v)
        cmd.angular.z = float(omega)
        self.cmd_pub.publish(cmd)

    def _stop_robot(self):
        cmd = Twist()
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = MPCControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
