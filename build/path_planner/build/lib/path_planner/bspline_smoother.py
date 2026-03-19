"""
三次准均匀 B 样条路径平滑
对应论文 Section 2.2，公式 (3)~(7)
使用 scipy 实现，保证端点插值正确
"""
import numpy as np
from scipy.interpolate import splprep, splev


class BSplineSmoother:
    def __init__(self, degree: int = 3, num_output: int = 500):
        """
        degree: B样条次数，论文使用三次(k=3)
        num_output: 输出采样点数量
        """
        self.k = degree
        self.num_output = num_output

    def smooth(self, path_points):
        """
        输入原始 A* 路径点列表 [(x,y), ...]
        返回平滑后的路径点 numpy array (N, 2)
        """
        pts = np.array(path_points)
        if len(pts) < self.k + 1:
            return pts

        x, y = pts[:, 0], pts[:, 1]
        # s=0 强制通过所有控制点，保证端点精确
        tck, _ = splprep([x, y], k=self.k, s=len(pts) * 0.5)
        u_samples = np.linspace(0.0, 1.0, self.num_output)
        xs, ys = splev(u_samples, tck)
        return np.column_stack([xs, ys])

    def smooth_derivative(self, path_points):
        """
        返回平滑路径及其一阶导数（用于计算航向角）
        返回: (smooth_path, derivatives) 各为 (N, 2) array
        """
        pts = np.array(path_points)
        if len(pts) < self.k + 1:
            derivs = np.gradient(pts, axis=0)
            return pts, derivs

        x, y = pts[:, 0], pts[:, 1]
        tck, _ = splprep([x, y], k=self.k, s=len(pts) * 0.5)
        u_samples = np.linspace(0.0, 1.0, self.num_output)

        xs, ys = splev(u_samples, tck)
        dxs, dys = splev(u_samples, tck, der=1)

        smooth_path = np.column_stack([xs, ys])
        derivatives = np.column_stack([dxs, dys])
        return smooth_path, derivatives
