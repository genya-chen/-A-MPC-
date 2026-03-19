#!/usr/bin/env python3
"""
路径规划 ROS2 节点
集成 A* + B样条平滑 + 等弧长离散化
订阅: /goal_pose (geometry_msgs/PoseStamped)
发布: /reference_path (nav_msgs/Path)
      /reference_path_marker (visualization_msgs/MarkerArray)
"""
import rclpy
from rclpy.node import Node
import numpy as np

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path, OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header

from .astar import AStarPlanner
from .bspline_smoother import BSplineSmoother
from .arc_discretizer import ArcLengthDiscretizer


class PathPlannerNode(Node):
    def __init__(self):
        super().__init__('path_planner_node')

        # 参数
        self.declare_parameter('grid_resolution', 0.5)
        self.declare_parameter('arc_interval', 0.1)
        self.declare_parameter('map_width', 30)
        self.declare_parameter('map_height', 20)
        self.declare_parameter('map_origin_x', -5.0)
        self.declare_parameter('map_origin_y', -8.0)

        self.res        = self.get_parameter('grid_resolution').value
        self.arc_intv   = self.get_parameter('arc_interval').value
        map_w           = self.get_parameter('map_width').value
        map_h           = self.get_parameter('map_height').value
        self.origin_x   = self.get_parameter('map_origin_x').value
        self.origin_y   = self.get_parameter('map_origin_y').value

        # 初始化模块
        self.smoother     = BSplineSmoother(degree=3, num_output=500)
        self.discretizer  = ArcLengthDiscretizer(arc_interval=self.arc_intv)

        # 默认空地图（等待 /map 话题或使用内置测试地图）
        self.grid_map = self._make_test_map(map_w, map_h)
        self.planner  = AStarPlanner(self.grid_map, resolution=self.res,
                                     origin_x=self.origin_x, origin_y=self.origin_y)

        # 机器人当前位置
        self.robot_x = 0.0
        self.robot_y = 0.0

        # 发布者 — 主路径（EBA，默认）
        self.path_pub      = self.create_publisher(Path, '/reference_path', 10)
        self.marker_pub    = self.create_publisher(MarkerArray, '/reference_path_marker', 10)
        # 额外发布3种路径供误差对比
        self.path_pub_a    = self.create_publisher(Path, '/reference_path_a',   10)
        self.path_pub_ba   = self.create_publisher(Path, '/reference_path_ba',  10)
        self.path_pub_eba  = self.create_publisher(Path, '/reference_path_eba', 10)
        # A* 原始路径（用于图5背景）
        self.raw_path_pub  = self.create_publisher(Path, '/raw_astar_path', 10)

        # 订阅者
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.init_pose_callback, 10)

        self.get_logger().info('PathPlannerNode started. Waiting for /goal_pose ...')

    def _make_test_map(self, w, h):
        """生成与 mpc_world.world 对应的测试栅格地图"""
        cols = int(w / self.res)
        rows = int(h / self.res)
        grid = np.zeros((rows, cols), dtype=np.int8)

        ox, oy = self.origin_x, self.origin_y

        def fill_rect(wx, wy, lx, ly):
            # 世界坐标转栅格，考虑 origin 偏移
            c0 = max(0, int((wx - lx/2 - ox) / self.res))
            c1 = min(cols, int((wx + lx/2 - ox) / self.res) + 1)
            r0 = max(0, int((wy - ly/2 - oy) / self.res))
            r1 = min(rows, int((wy + ly/2 - oy) / self.res) + 1)
            grid[r0:r1, c0:c1] = 1

        def fill_circle(cx, cy, r):
            for row in range(rows):
                for col in range(cols):
                    wx = col * self.res + ox
                    wy = row * self.res + oy
                    if (wx - cx)**2 + (wy - cy)**2 <= r**2:
                        grid[row, col] = 1

        # 对应 world 文件中的障碍物，膨胀 0.5m（机器人半径 0.225m + 安全余量）
        inflate = 0.5
        # wall_1: pose(5,0), size(0.2, 4.0)
        fill_rect(5.0,  0.0,  0.2 + inflate*2, 4.0 + inflate*2)
        # wall_2: pose(3,3), 旋转90°，原始size(0.2,3.0) -> 旋转后 lx=3.0, ly=0.2
        fill_rect(3.0,  3.0,  3.0 + inflate*2, 0.2 + inflate*2)
        # wall_3: pose(7,-3), size(0.2, 3.0)
        fill_rect(7.0, -3.0,  0.2 + inflate*2, 3.0 + inflate*2)
        # cylinder_1: pose(8,2), radius=0.4
        fill_circle(8.0, 2.0, 0.4 + inflate)

        return grid

    def map_callback(self, msg: OccupancyGrid):
        """接收 ROS 占用栅格地图"""
        w = msg.info.width
        h = msg.info.height
        self.res = msg.info.resolution
        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y
        data = np.array(msg.data, dtype=np.int8).reshape((h, w))
        self.grid_map = (data > 50).astype(np.int8)
        self.planner  = AStarPlanner(self.grid_map, resolution=self.res,
                                     origin_x=self.origin_x, origin_y=self.origin_y)
        self.get_logger().info(f'Map updated: {w}x{h}, res={self.res}, origin=({self.origin_x},{self.origin_y})')

    def init_pose_callback(self, msg: PoseWithCovarianceStamped):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def goal_callback(self, msg: PoseStamped):
        import math
        goal_x = msg.pose.position.x
        goal_y = msg.pose.position.y
        frame  = msg.header.frame_id or 'map'
        self.get_logger().info(f'Goal received: ({goal_x:.2f}, {goal_y:.2f})')

        # Step1: A* 规划
        raw_path = self.planner.plan(
            (self.robot_x, self.robot_y),
            (goal_x, goal_y)
        )
        if raw_path is None:
            self.get_logger().warn('A* failed: no path found')
            return
        self.get_logger().info(f'A* path: {len(raw_path)} points')

        # 发布 A* 原始路径（图5背景用）
        self._publish_raw_path(raw_path, frame)

        # ── M-MPC-A：直接对 A* 路径等弧长离散（无B样条）──
        raw_np = np.array(raw_path)
        pts_a = self.discretizer.discretize(raw_np)
        if pts_a:
            self.path_pub_a.publish(self._make_path_msg(pts_a, frame))

        # ── M-MPC-BA：B样条平滑 + 等弧长离散 ──
        smooth_path, _ = self.smoother.smooth_derivative(raw_path)
        pts_ba = self.discretizer.discretize(smooth_path)
        if pts_ba:
            self.path_pub_ba.publish(self._make_path_msg(pts_ba, frame))

        # ── M-MPC-EBA（默认）：等弧长离散 + B样条平滑 ──
        # 先等弧长离散 A* 路径，再对离散点做B样条
        pts_pre = self.discretizer.discretize(raw_np)
        if pts_pre:
            pre_xy = np.array([[p['x'], p['y']] for p in pts_pre])
            smooth_eba, _ = self.smoother.smooth_derivative(pre_xy)
            pts_eba = self.discretizer.discretize(smooth_eba)
        else:
            pts_eba = pts_ba  # fallback

        if not pts_eba:
            self.get_logger().warn('EBA discretization failed')
            return
        self.get_logger().info(f'EBA path: {len(pts_eba)} points')

        # 主路径用 EBA（控制器跟踪）
        path_msg = self._make_path_msg(pts_eba, frame)
        self.path_pub.publish(path_msg)
        self.path_pub_eba.publish(path_msg)
        self._publish_markers(pts_eba, frame)

    def _make_path_msg(self, ref_points, frame_id):
        import math
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = frame_id
        for pt in ref_points:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = pt['x']
            pose.pose.position.y = pt['y']
            pose.pose.position.z = 0.0
            pose.pose.orientation.z = math.sin(pt['theta'] / 2.0)
            pose.pose.orientation.w = math.cos(pt['theta'] / 2.0)
            path_msg.poses.append(pose)
        return path_msg

    def _publish_raw_path(self, raw_path, frame_id):
        """发布 A* 原始路径（无航向角，仅位置）"""
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = frame_id
        for (x, y) in raw_path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        self.raw_path_pub.publish(path_msg)

    def _publish_path(self, ref_points, frame_id):
        self.path_pub.publish(self._make_path_msg(ref_points, frame_id))

    def _publish_markers(self, ref_points, frame_id):
        marker_array = MarkerArray()
        now = self.get_clock().now().to_msg()

        # 路径线
        line_marker = Marker()
        line_marker.header.stamp = now
        line_marker.header.frame_id = frame_id
        line_marker.ns = 'path'
        line_marker.id = 0
        line_marker.type = Marker.LINE_STRIP
        line_marker.action = Marker.ADD
        line_marker.scale.x = 0.05
        line_marker.color.r = 0.0
        line_marker.color.g = 1.0
        line_marker.color.b = 0.0
        line_marker.color.a = 1.0

        from geometry_msgs.msg import Point
        for pt in ref_points:
            p = Point()
            p.x = pt['x']
            p.y = pt['y']
            p.z = 0.05
            line_marker.points.append(p)

        marker_array.markers.append(line_marker)
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = PathPlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
