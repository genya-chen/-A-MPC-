#!/usr/bin/env python3
"""
跟踪误差记录与绘图节点
复刻论文图5（轨迹对比）、图6（位移误差）、图7（航向误差）

使用方法：
  1. 启动仿真和所有节点
  2. ros2 run mpc_controller error_recorder_node
  3. 依次用3种路径跑完仿真（切换 /reference_path 话题）
  4. Ctrl+C 保存图片到 ~/mpc_results/
"""
import rclpy
from rclpy.node import Node
import numpy as np
import math
import os
import threading
import signal
import sys

from nav_msgs.msg import Odometry, Path


class Recorder:
    """单条曲线的数据记录器"""
    def __init__(self):
        self.ref_path   = None
        self.arc_lengths = None
        self.s_list  = []
        self.ed_list = []
        self.eth_list = []
        self.rx_list = []
        self.ry_list = []
        self.last_xy = None

    def set_path(self, pts):
        arr = np.array(pts)
        diffs = np.diff(arr[:, :2], axis=0)
        seg = np.linalg.norm(diffs, axis=1)
        self.arc_lengths = np.concatenate([[0.0], np.cumsum(seg)])
        self.ref_path = arr
        self.s_list.clear()
        self.ed_list.clear()
        self.eth_list.clear()
        self.rx_list.clear()
        self.ry_list.clear()
        self.last_xy = None

    def update(self, x, y, theta):
        if self.ref_path is None:
            return
        if self.last_xy is not None:
            if abs(x - self.last_xy[0]) < 0.02 and abs(y - self.last_xy[1]) < 0.02:
                return
        self.last_xy = (x, y)

        dists = np.linalg.norm(self.ref_path[:, :2] - np.array([x, y]), axis=1)
        idx = int(np.argmin(dists))
        s = self.arc_lengths[idx]

        ref_x, ref_y, ref_theta = self.ref_path[idx]
        dx = x - ref_x
        dy = y - ref_y
        ed = -math.sin(ref_theta) * dx + math.cos(ref_theta) * dy

        eth = theta - ref_theta
        while eth >  math.pi: eth -= 2 * math.pi
        while eth < -math.pi: eth += 2 * math.pi

        self.s_list.append(s)
        self.ed_list.append(ed)
        self.eth_list.append(eth)
        self.rx_list.append(x)
        self.ry_list.append(y)

    def has_data(self):
        return len(self.s_list) > 5


class ErrorRecorderNode(Node):
    def __init__(self):
        super().__init__('error_recorder_node')

        self.lock = threading.Lock()
        self.rec_a   = Recorder()
        self.rec_ba  = Recorder()
        self.rec_eba = Recorder()

        # mode 参数：a / ba / eba，决定本次记录哪条曲线
        self.declare_parameter('mode', 'eba')
        self.mode = self.get_parameter('mode').value
        if self.mode not in ('a', 'ba', 'eba'):
            self.get_logger().warn(f'Unknown mode "{self.mode}", defaulting to eba')
            self.mode = 'eba'

        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_theta = 0.0

        # 只订阅本次模式对应的路径话题
        topic_map = {
            'a':   '/reference_path_a',
            'ba':  '/reference_path_ba',
            'eba': '/reference_path',
        }
        self.create_subscription(Path, topic_map[self.mode], self._path_cb, 10)
        self.create_subscription(Path, '/raw_astar_path', self._raw_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)

        self.raw_path_xy = None

        self.get_logger().info(
            f'ErrorRecorderNode started. mode={self.mode}, '
            f'path_topic={topic_map[self.mode]}\n'
            '  Press Ctrl+C to save figures to ~/mpc_results/')

    # ── 路径回调 ──────────────────────────────────────────────
    def _parse_path(self, msg):
        pts = []
        for pose in msg.poses:
            x = pose.pose.position.x
            y = pose.pose.position.y
            q = pose.pose.orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            theta = math.atan2(siny, cosy)
            pts.append([x, y, theta])
        return pts

    def _path_cb(self, msg):
        rec = {'a': self.rec_a, 'ba': self.rec_ba, 'eba': self.rec_eba}[self.mode]
        with self.lock:
            rec.set_path(self._parse_path(msg))

    def _raw_cb(self, msg):
        with self.lock:
            self.raw_path_xy = np.array([
                [p.pose.position.x, p.pose.position.y] for p in msg.poses])

    # ── Odom 回调 ─────────────────────────────────────────────
    def _odom_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        theta = math.atan2(siny, cosy)
        rec = {'a': self.rec_a, 'ba': self.rec_ba, 'eba': self.rec_eba}[self.mode]
        with self.lock:
            self.cur_x = x
            self.cur_y = y
            self.cur_theta = theta
            rec.update(x, y, theta)

    def save_and_plot(self):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        import matplotlib.patches as patches

        out_dir = os.path.expanduser('~/mpc_results')
        os.makedirs(out_dir, exist_ok=True)

        with self.lock:
            ra  = self.rec_a
            rba = self.rec_ba
            reb = self.rec_eba
            raw_xy = self.raw_path_xy

        # 保存本次数据到 npy，方便多次跑后合并
        for name, rec in [('a', ra), ('ba', rba), ('eba', reb)]:
            if rec.has_data():
                np.save(os.path.join(out_dir, f'data_{name}_s.npy'),   np.array(rec.s_list))
                np.save(os.path.join(out_dir, f'data_{name}_ed.npy'),  np.array(rec.ed_list))
                np.save(os.path.join(out_dir, f'data_{name}_eth.npy'), np.array(rec.eth_list))
                np.save(os.path.join(out_dir, f'data_{name}_rx.npy'),  np.array(rec.rx_list))
                np.save(os.path.join(out_dir, f'data_{name}_ry.npy'),  np.array(rec.ry_list))
                print(f'Saved data_{name}_*.npy')
        if raw_xy is not None:
            np.save(os.path.join(out_dir, 'data_raw_xy.npy'), raw_xy)
        if reb.ref_path is not None:
            np.save(os.path.join(out_dir, 'data_bspline.npy'), reb.ref_path)

        # 尝试从 npy 加载（合并多次跑的数据）
        def load(tag, key):
            p = os.path.join(out_dir, f'data_{tag}_{key}.npy')
            return np.load(p) if os.path.exists(p) else None

        # 障碍物定义
        obs_list = [
            dict(type='rect',   x=5.0, y=0.0,  lx=0.2, ly=4.0, c='#cc4444'),
            dict(type='rect',   x=3.0, y=3.0,  lx=3.0, ly=0.2, c='#44aa44'),
            dict(type='rect',   x=7.0, y=-3.0, lx=0.2, ly=3.0, c='#4444cc'),
            dict(type='circle', x=8.0, y=2.0,  r=0.4,           c='#aaaa00'),
        ]

        def draw_obs(ax):
            for o in obs_list:
                if o['type'] == 'rect':
                    ax.add_patch(patches.Rectangle(
                        (o['x']-o['lx']/2, o['y']-o['ly']/2),
                        o['lx'], o['ly'], facecolor=o['c'], alpha=0.5, edgecolor='k', lw=0.8))
                else:
                    ax.add_patch(patches.Circle(
                        (o['x'], o['y']), o['r'],
                        facecolor=o['c'], alpha=0.5, edgecolor='k', lw=0.8))

        # ── 图5：轨迹对比 ──────────────────────────────────────
        fig5, ax5 = plt.subplots(figsize=(9, 8))
        draw_obs(ax5)

        raw_xy_f = load('raw_xy', '') if raw_xy is None else raw_xy
        # load('raw_xy','') 路径不对，修正：
        raw_p = os.path.join(out_dir, 'data_raw_xy.npy')
        if raw_xy is not None:
            ax5.plot(raw_xy[:, 0], raw_xy[:, 1],
                     color='#888888', lw=4, alpha=0.5, zorder=1, label='A* 路径')
        elif os.path.exists(raw_p):
            d = np.load(raw_p)
            ax5.plot(d[:, 0], d[:, 1], color='#888888', lw=4, alpha=0.5, zorder=1, label='A* 路径')

        bsp_p = os.path.join(out_dir, 'data_bspline.npy')
        if reb.ref_path is not None:
            bsp = reb.ref_path
            ax5.plot(bsp[:, 0], bsp[:, 1], color='#bbbbbb', lw=8, alpha=0.35, zorder=2, label='B-spline 路径')
        elif os.path.exists(bsp_p):
            bsp = np.load(bsp_p)
            ax5.plot(bsp[:, 0], bsp[:, 1], color='#bbbbbb', lw=8, alpha=0.35, zorder=2, label='B-spline 路径')

        for tag, color, ls, lw, label, zo in [
            ('a',   '#e6a817', '-.', 2.5, 'M-MPC-A',   4),
            ('ba',  '#2255cc', '--', 2.5, 'M-MPC-BA',  5),
            ('eba', '#cc2222', '-',  2.5, 'M-MPC-EBA', 6),
        ]:
            rx = load(tag, 'rx')
            ry = load(tag, 'ry')
            if rx is not None and len(rx) > 2:
                ax5.plot(rx, ry, color=color, ls=ls, lw=lw, zorder=zo, label=label)
                if tag == 'eba':
                    ax5.plot(rx[0], ry[0], marker=(3,0,0), ms=12, color='k', zorder=7, label='起点')

        ax5.set_xlabel('X/m', fontsize=12)
        ax5.set_ylabel('Y/m', fontsize=12)
        ax5.set_title('图5  不同路径预处理策略下的路径跟踪结果', fontsize=13)
        ax5.legend(loc='upper left', fontsize=10, framealpha=0.9)
        ax5.set_aspect('equal')
        ax5.grid(True, alpha=0.3)
        fig5.tight_layout()
        fig5.savefig(os.path.join(out_dir, 'fig5_trajectory.png'), dpi=150)
        print('Saved fig5_trajectory.png')

        # ── 图6：位移误差 ──────────────────────────────────────
        fig6, ax6 = plt.subplots(figsize=(9, 4))
        for tag, color, ls, label in [
            ('eba', '#cc2222', '-',  'M-MPC-EBA'),
            ('ba',  '#2255cc', '--', 'M-MPC-BA'),
            ('a',   '#e6a817', '-.', 'M-MPC-A'),
        ]:
            s  = load(tag, 's')
            ed = load(tag, 'ed')
            if s is not None and len(s) > 2:
                ax6.plot(s, ed, color=color, ls=ls, lw=2.0, label=label)
        ax6.axhline(0, color='k', lw=0.8, ls='--')
        ax6.set_xlabel('L/m', fontsize=12)
        ax6.set_ylabel('$e_d$/m', fontsize=12)
        ax6.set_title('图6  不同路径预处理策略下的位移误差', fontsize=13)
        ax6.legend(fontsize=10)
        ax6.grid(True, alpha=0.3)
        ax6.set_ylim(-0.25, 0.25)
        fig6.tight_layout()
        fig6.savefig(os.path.join(out_dir, 'fig6_displacement_error.png'), dpi=150)
        print('Saved fig6_displacement_error.png')

        # ── 图7：航向误差 ──────────────────────────────────────
        fig7, ax7 = plt.subplots(figsize=(9, 4))
        for tag, color, ls, label in [
            ('eba', '#cc2222', '-',  'M-MPC-EBA'),
            ('ba',  '#2255cc', '--', 'M-MPC-BA'),
            ('a',   '#e6a817', '-.', 'M-MPC-A'),
        ]:
            s   = load(tag, 's')
            eth = load(tag, 'eth')
            if s is not None and len(s) > 2:
                ax7.plot(s, eth, color=color, ls=ls, lw=2.0, label=label)
        ax7.axhline(0, color='k', lw=0.8, ls='--')
        ax7.set_xlabel('L/m', fontsize=12)
        ax7.set_ylabel('$e_\\theta$/rad', fontsize=12)
        ax7.set_title('图7  不同路径预处理策略下的航向误差', fontsize=13)
        ax7.legend(fontsize=10)
        ax7.grid(True, alpha=0.3)
        ax7.set_ylim(-0.9, 0.5)
        fig7.tight_layout()
        fig7.savefig(os.path.join(out_dir, 'fig7_heading_error.png'), dpi=150)
        print('Saved fig7_heading_error.png')

        # 统计数据
        for tag, name in [('a','M-MPC-A'), ('ba','M-MPC-BA'), ('eba','M-MPC-EBA')]:
            ed  = load(tag, 'ed')
            eth = load(tag, 'eth')
            if ed is not None and len(ed) > 2:
                print(f'{name}: ed_mean={np.mean(np.abs(ed))*100:.4f}cm '
                      f'ed_max={np.max(np.abs(ed))*100:.4f}cm '
                      f'eth_mean={np.degrees(np.mean(np.abs(eth))):.4f}° '
                      f'eth_max={np.degrees(np.max(np.abs(eth))):.4f}°')

        print(f'\nAll figures saved to: {out_dir}')


def main(args=None):
    rclpy.init(args=args)
    node = ErrorRecorderNode()

    def shutdown_handler(sig, frame):
        node.save_and_plot()
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, shutdown_handler)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
