"""Validate navigation goals against the live costmap and robot footprint."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import label as connected_components


LETHAL_COST = 100
INSCRIBED_COST = 99

_REASON_LABELS = {
    'on_obstacle': 'INVALID GOAL\n(ON OBSTACLE)',
    'footprint_collision': 'INVALID GOAL\n(FOOTPRINT BLOCKED)',
    'out_of_bounds': 'INVALID GOAL\n(OUT OF BOUNDS)',
    'unknown_space': 'INVALID GOAL\n(UNKNOWN AREA)',
    'unreachable': 'INVALID GOAL\n(UNREACHABLE)',
    'no_costmap': 'INVALID GOAL\n(MAP NOT READY)',
    'tf_unavailable': 'INVALID GOAL\n(TF UNAVAILABLE)',
    'invalid_pose': 'INVALID GOAL\n(INVALID POSE)',
}

_REASON_ZH = {
    'on_obstacle': '终点位于障碍物或禁行区内',
    'footprint_collision': '终点处车体轮廓与障碍物重叠',
    'out_of_bounds': '终点超出地图范围',
    'unknown_space': '终点位于未知区域',
    'unreachable': '终点被障碍或墙体隔断无法到达',
    'no_costmap': '全局代价地图尚未就绪',
    'tf_unavailable': '目标坐标系转换不可用',
    'invalid_pose': '目标位姿包含无效数值',
}


@dataclass(frozen=True)
class GoalCheckResult:
    valid: bool
    reason: str
    cost: int | None = None


def reason_display_text(reason):
    return _REASON_LABELS.get(reason, 'INVALID GOAL')


def reason_zh(reason):
    return _REASON_ZH.get(reason, '目标无效')


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _points_in_convex_polygon(points, polygon):
    poly = np.asarray(polygon, dtype=float)
    if len(poly) < 3:
        return np.ones(len(points), dtype=bool)
    edges = np.roll(poly, -1, axis=0) - poly
    area2 = float(np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - poly[:, 1] * np.roll(poly[:, 0], -1)))
    sign = 1.0 if area2 >= 0.0 else -1.0
    inside = np.ones(len(points), dtype=bool)
    for vertex, edge in zip(poly, edges):
        cross = edge[0] * (points[:, 1] - vertex[1]) - edge[1] * (points[:, 0] - vertex[0])
        inside &= (sign * cross) >= -1e-9
    return inside


def sample_footprint_world(x, y, yaw, footprint, step=0.025):
    poly = np.asarray(footprint, dtype=float)
    if poly.ndim != 2 or len(poly) < 3 or poly.shape[1] != 2:
        return np.empty((0, 2), dtype=float)
    step = max(float(step), 0.01)
    min_x, min_y = poly.min(axis=0)
    max_x, max_y = poly.max(axis=0)
    nx = max(2, int(math.ceil((max_x - min_x) / step)) + 1)
    ny = max(2, int(math.ceil((max_y - min_y) / step)) + 1)
    gx, gy = np.meshgrid(np.linspace(min_x, max_x, nx), np.linspace(min_y, max_y, ny))
    candidates = np.column_stack((gx.ravel(), gy.ravel()))
    local = np.vstack((poly, candidates[_points_in_convex_polygon(candidates, poly)]))
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, s], [-s, c]])
    return local @ rot + np.array([x, y], dtype=float)


class CostmapView:
    """Read-only view over a 2D OccupancyGrid for fast goal feasibility checks."""

    def __init__(self, grid, resolution, origin, yaw=0.0):
        self.grid = np.asarray(grid, dtype=np.int16)
        self.resolution = float(resolution)
        self.origin = np.asarray(origin, dtype=float)
        self.yaw = float(yaw)
        if (self.grid.ndim != 2 or not self.grid.size or not math.isfinite(self.resolution)
                or self.resolution <= 0.0 or self.origin.shape != (2,)
                or not np.isfinite(self.origin).all() or not math.isfinite(self.yaw)):
            raise ValueError('invalid costmap grid parameters')
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        # Converts world delta (x - origin_x, y - origin_y) into map-aligned coordinates.
        self._world_to_map = np.array([[c, -s], [s, c]])
        self._components = None

    def _to_cells(self, points_xy):
        pts = np.asarray(points_xy, dtype=float)
        local = (pts - self.origin) @ self._world_to_map
        cols = np.floor(local[:, 0] / self.resolution + 1e-10).astype(np.intp)
        rows = np.floor(local[:, 1] / self.resolution + 1e-10).astype(np.intp)
        return rows, cols

    def world_to_cell(self, x, y):
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        rows, cols = self._to_cells(np.array([[x, y]], dtype=float))
        row, col = int(rows[0]), int(cols[0])
        height, width = self.grid.shape
        if row < 0 or col < 0 or row >= height or col >= width:
            return None
        return row, col

    def _free_components(self):
        if self._components is None:
            traversable = (self.grid >= 0) & (self.grid < INSCRIBED_COST)
            self._components, _ = connected_components(traversable, structure=np.ones((3, 3), dtype=int))
        return self._components

    def evaluate_goal(self, x, y, yaw, footprint=(), *, robot_xy=None, check_connectivity=True):
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return GoalCheckResult(False, 'invalid_pose', None)
        cell = self.world_to_cell(x, y)
        if cell is None:
            return GoalCheckResult(False, 'out_of_bounds', None)
        cost = int(self.grid[cell])
        if cost < 0:
            return GoalCheckResult(False, 'unknown_space', cost)
        if cost >= INSCRIBED_COST:
            return GoalCheckResult(False, 'on_obstacle', cost)
        if footprint:
            samples = sample_footprint_world(x, y, yaw, footprint, step=self.resolution * 0.5)
            if len(samples):
                rows, cols = self._to_cells(samples)
                height, width = self.grid.shape
                if np.any((rows < 0) | (cols < 0) | (rows >= height) | (cols >= width)):
                    return GoalCheckResult(False, 'out_of_bounds', cost)
                values = self.grid[rows, cols]
                if np.any(values >= LETHAL_COST):
                    return GoalCheckResult(False, 'footprint_collision', int(values.max()))
                if np.any(values < 0):
                    return GoalCheckResult(False, 'unknown_space', -1)
        if check_connectivity and robot_xy is not None:
            rcell = self.world_to_cell(robot_xy[0], robot_xy[1])
            if rcell is not None and 0 <= int(self.grid[rcell]) < INSCRIBED_COST:
                comp = self._free_components()
                if int(comp[rcell]) != int(comp[cell]):
                    return GoalCheckResult(False, 'unreachable', cost)
        return GoalCheckResult(True, 'ok', cost)
