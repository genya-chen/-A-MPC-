"""
A* 路径规划
对应论文 Section 2.1
启发函数使用曼哈顿距离，支持8邻域搜索
"""
import heapq
import numpy as np


class AStarPlanner:
    def __init__(self, grid_map: np.ndarray, resolution: float = 0.5,
                 origin_x: float = 0.0, origin_y: float = 0.0):
        """
        grid_map:   2D numpy array, 0=free, 1=obstacle
        resolution: 每个栅格对应的实际距离(m)
        origin_x/y: 地图左下角在世界坐标系中的位置
        """
        self.map = grid_map
        self.res = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.rows, self.cols = grid_map.shape
        # 8邻域移动方向及代价
        self.motions = [
            (0,  1,  1.0), (0, -1,  1.0),
            (1,  0,  1.0), (-1, 0,  1.0),
            (1,  1,  1.414), (1, -1, 1.414),
            (-1, 1,  1.414), (-1,-1, 1.414),
        ]

    def _heuristic(self, a, b):
        # 曼哈顿距离，对应论文公式(2)
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def _world_to_grid(self, x, y):
        col = int((x - self.origin_x) / self.res)
        row = int((y - self.origin_y) / self.res)
        return (row, col)

    def _grid_to_world(self, row, col):
        x = col * self.res + self.res / 2 + self.origin_x
        y = row * self.res + self.res / 2 + self.origin_y
        return (x, y)

    def _in_bounds(self, row, col):
        return 0 <= row < self.rows and 0 <= col < self.cols

    def _is_free(self, row, col):
        return self.map[row, col] == 0

    def plan(self, start_world, goal_world):
        """
        start_world, goal_world: (x, y) 世界坐标
        返回: list of (x, y) 世界坐标路径点，失败返回 None
        """
        start = self._world_to_grid(*start_world)
        goal  = self._world_to_grid(*goal_world)

        if not self._in_bounds(*start) or not self._in_bounds(*goal):
            self._log_oob(start_world, goal_world, start, goal)
            return None
        if not self._is_free(*start) or not self._is_free(*goal):
            return None

        # open_list: (f, g, node)
        open_list = []
        heapq.heappush(open_list, (0.0, 0.0, start))

        came_from = {}
        g_score = {start: 0.0}

        while open_list:
            _, g, current = heapq.heappop(open_list)

            if current == goal:
                return self._reconstruct_path(came_from, current)

            if g > g_score.get(current, float('inf')):
                continue

            for dr, dc, cost in self.motions:
                nb = (current[0] + dr, current[1] + dc)
                if not self._in_bounds(*nb) or not self._is_free(*nb):
                    continue
                new_g = g_score[current] + cost
                if new_g < g_score.get(nb, float('inf')):
                    g_score[nb] = new_g
                    f = new_g + self._heuristic(nb, goal)
                    came_from[nb] = current
                    heapq.heappush(open_list, (f, new_g, nb))

        return None  # 无路径

    def _log_oob(self, sw, gw, sg, gg):
        print(f'[AStarPlanner] OOB: start_world={sw} -> grid={sg}, '
              f'goal_world={gw} -> grid={gg}, '
              f'map=({self.rows},{self.cols}), '
              f'origin=({self.origin_x},{self.origin_y})')

    def _reconstruct_path(self, came_from, current):
        path = []
        while current in came_from:
            path.append(self._grid_to_world(*current))
            current = came_from[current]
        path.append(self._grid_to_world(*current))
        path.reverse()
        return path
