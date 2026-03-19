#!/usr/bin/env python3
"""
实时轨迹绘图节点（不依赖 RViz）
订阅 /odom 和 /reference_path，用 matplotlib 实时显示轨迹
"""
import rclpy
from rclpy.node import Node
import numpy as np
import math
import threading
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches

from nav_msgs.msg import Odometry, Path


class TrajectoryPlotNode(Node):
    def __init__(self):
        super().__init__('trajectory_plot_node')

        self.robot_x = []
        self.robot_y = []
        self.ref_x = []
        self.ref_y = []
        self.lock = threading.Lock()

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Path, '/reference_path', self.path_cb, 10)

        # 启动绘图线程
        self.plot_thread = threading.Thread(target=self._plot_loop, daemon=True)
        self.plot_thread.start()
        self.get_logger().info('TrajectoryPlotNode started.')

    def odom_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        with self.lock:
            if (not self.robot_x or
                    abs(x - self.robot_x[-1]) > 0.02 or
                    abs(y - self.robot_y[-1]) > 0.02):
                self.robot_x.append(x)
                self.robot_y.append(y)

    def path_cb(self, msg):
        xs = [p.pose.position.x for p in msg.poses]
        ys = [p.pose.position.y for p in msg.poses]
        with self.lock:
            self.ref_x = xs
            self.ref_y = ys
            self.robot_x.clear()
            self.robot_y.clear()

    def _plot_loop(self):
        plt.ion()
        fig, ax = plt.subplots(figsize=(8, 6))

        # 障碍物（与 world 文件对应）
        obstacles = [
            dict(type='rect', x=5.0,  y=0.0,  lx=0.2, ly=4.0, color='red'),
            dict(type='rect', x=3.0,  y=3.0,  lx=3.0, ly=0.2, color='green'),
            dict(type='rect', x=7.0,  y=-3.0, lx=0.2, ly=3.0, color='blue'),
            dict(type='circle', x=8.0, y=2.0, r=0.4,  color='yellow'),
        ]

        while plt.fignum_exists(fig.number):
            ax.cla()
            ax.set_xlim(-5, 20)
            ax.set_ylim(-8, 12)
            ax.set_aspect('equal')
            ax.grid(True, alpha=0.3)
            ax.set_title('Robot Trajectory')
            ax.set_xlabel('X (m)')
            ax.set_ylabel('Y (m)')

            # 画障碍物
            for obs in obstacles:
                if obs['type'] == 'rect':
                    rect = patches.Rectangle(
                        (obs['x'] - obs['lx']/2, obs['y'] - obs['ly']/2),
                        obs['lx'], obs['ly'],
                        linewidth=1, edgecolor='black',
                        facecolor=obs['color'], alpha=0.5)
                    ax.add_patch(rect)
                else:
                    circ = patches.Circle(
                        (obs['x'], obs['y']), obs['r'],
                        linewidth=1, edgecolor='black',
                        facecolor=obs['color'], alpha=0.5)
                    ax.add_patch(circ)

            with self.lock:
                rx = list(self.robot_x)
                ry = list(self.robot_y)
                px = list(self.ref_x)
                py = list(self.ref_y)

            # 画参考路径
            if px:
                ax.plot(px, py, 'g--', linewidth=1.5, label='Reference path')
                ax.plot(px[0], py[0], 'gs', markersize=8)
                ax.plot(px[-1], py[-1], 'g*', markersize=12)

            # 画实际轨迹
            if rx:
                ax.plot(rx, ry, 'c-', linewidth=2, label='Actual trajectory')
                ax.plot(rx[-1], ry[-1], 'bo', markersize=10, label='Robot')

            ax.legend(loc='upper left', fontsize=8)
            plt.pause(0.2)

        plt.ioff()


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlotNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
