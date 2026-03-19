"""
等弧长间距离散化
对应论文 Section 2.3，公式 (8)~(18)
将平滑路径按等弧长间距重新采样，并计算每点航向角
"""
import numpy as np


class ArcLengthDiscretizer:
    def __init__(self, arc_interval: float = 0.1):
        """
        arc_interval: 等弧长离散间隔 delta_Ldis (m)，对应论文公式中的 ΔLdis
        """
        self.arc_interval = arc_interval

    def discretize(self, smooth_path: np.ndarray):
        """
        输入: smooth_path (N, 2) 平滑路径点
        输出: ref_points list of dict {'x', 'y', 'theta'}
              对应论文公式(17) ζref = [xk, yk, θk]^T
        """
        # Step1: 计算相邻点弧长，对应公式(10)
        diffs = np.diff(smooth_path, axis=0)
        seg_lengths = np.linalg.norm(diffs, axis=1)  # ΔLk

        # Step2: 累积弧长，对应公式(11)
        cum_lengths = np.concatenate([[0.0], np.cumsum(seg_lengths)])
        total_length = cum_lengths[-1]

        if total_length < self.arc_interval:
            return []

        # Step3: 按等弧长间隔插值，对应公式(12)~(14)
        num_points = int(total_length / self.arc_interval)
        ref_points = []

        for i in range(num_points + 1):
            Ld = i * self.arc_interval
            if Ld > total_length:
                break

            # 找到 Lk <= Ld < Lk+1 的区间
            idx = np.searchsorted(cum_lengths, Ld, side='right') - 1
            idx = np.clip(idx, 0, len(smooth_path) - 2)

            Lk   = cum_lengths[idx]
            Lk1  = cum_lengths[idx + 1]
            Pk   = smooth_path[idx]
            Pk1  = smooth_path[idx + 1]

            # 插值系数 α，对应公式(12)
            dL = Lk1 - Lk
            alpha = (Ld - Lk) / dL if dL > 1e-10 else 0.0

            # 插值坐标，对应公式(13)(14)
            xd = Pk[0] + alpha * (Pk1[0] - Pk[0])
            yd = Pk[1] + alpha * (Pk1[1] - Pk[1])

            ref_points.append({'x': xd, 'y': yd, 'theta': None, 'idx': idx, 'alpha': alpha})

        # Step4: 计算每点航向角，对应公式(15)(16)
        self._compute_headings(ref_points, smooth_path, cum_lengths)

        return ref_points

    def _compute_headings(self, ref_points, smooth_path, cum_lengths):
        """
        基于前后相邻点计算航向角，对应论文公式(15)(16)
        θk = atan2(dy/dL, dx/dL)
        """
        for i, pt in enumerate(ref_points):
            if i == 0:
                # 起点：用前向差分
                if len(ref_points) > 1:
                    dx = ref_points[1]['x'] - pt['x']
                    dy = ref_points[1]['y'] - pt['y']
                else:
                    dx, dy = 1.0, 0.0
            elif i == len(ref_points) - 1:
                # 终点：用后向差分
                dx = pt['x'] - ref_points[i-1]['x']
                dy = pt['y'] - ref_points[i-1]['y']
            else:
                # 中间点：中心差分
                dx = ref_points[i+1]['x'] - ref_points[i-1]['x']
                dy = ref_points[i+1]['y'] - ref_points[i-1]['y']

            pt['theta'] = np.arctan2(dy, dx)

    def to_numpy(self, ref_points):
        """
        将参考点列表转为 (N, 3) numpy array [x, y, theta]
        对应论文公式(17)(18) Pref = {ζ0, ζ1, ..., ζN-1}
        """
        if not ref_points:
            return np.zeros((0, 3))
        arr = np.array([[p['x'], p['y'], p['theta']] for p in ref_points])
        return arr
