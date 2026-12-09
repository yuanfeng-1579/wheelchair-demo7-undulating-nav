"""Conservatively remove scan endpoints supported as road, not as free rays."""

import numpy as np
from scipy.ndimage import distance_transform_edt

from lidar3d_perception.geometry import transform_points


class SlopeScanFilter:
    surface_ttl_ns = 250_000_000
    cache_ttl_ns = 15_000_000_000
    cache_resolution = .10
    max_distance = 6.0

    def __init__(self, footprint):
        self.footprint = np.asarray(footprint, dtype=float)
        if self.footprint.ndim != 2 or self.footprint.shape[1] != 2 or len(self.footprint) < 3:
            raise ValueError('expected a polygon footprint')
        self.surface = None
        self.structures = None
        self.cache = {}
        self.last_scan_ns = None

    def update_static_map(self, structures):
        self.structures = structures

    def update_road_surface_arrays(self, origin_x, origin_y, resolution, elevation, slope, supported, hazard,
                                   odom_to_base3d, stamp_ns):
        elevation, slope = np.asarray(elevation), np.asarray(slope)
        supported, hazard = np.asarray(supported, bool), np.asarray(hazard, bool)
        if (elevation.ndim != 2 or min(elevation.shape) < 2 or resolution <= 0 or
                any(field.shape != elevation.shape for field in (slope, supported, hazard))):
            raise ValueError('invalid road-surface grid')
        if self.surface is not None and stamp_ns < self.surface[-1]:
            return
        safe = supported & np.isfinite(elevation) & np.isfinite(slope) & (np.abs(slope) <= .25)
        if hazard.any():
            safe &= distance_transform_edt(~hazard, sampling=resolution) > .15
        self.surface = ((origin_x, origin_y), resolution, elevation, safe, odom_to_base3d, stamp_ns)
        stride = max(1, int(self.cache_resolution / resolution + 1e-6))
        rows, columns = np.nonzero(safe)
        selected = (rows % stride == 0) & (columns % stride == 0)
        rows, columns = rows[selected], columns[selected]
        local = np.column_stack((origin_x + columns * resolution, origin_y + rows * resolution,
                                 elevation[rows, columns]))
        self.remember_traversed_cells(transform_points(local, *odom_to_base3d), stamp_ns)
        if hazard.any():
            rows, columns = np.nonzero(hazard)
            local = np.column_stack((origin_x + columns * resolution, origin_y + rows * resolution,
                                     np.where(np.isfinite(elevation[rows, columns]), elevation[rows, columns], 0.0)))
            for point in transform_points(local, *odom_to_base3d):
                key = np.floor(point[:2] / self.cache_resolution).astype(int)
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        self.cache.pop((key[0] + dx, key[1] + dy), None)

    def remember_traversed_cells(self, odom_points_xyz, stamp_ns):
        points = np.asarray(odom_points_xyz, dtype=float).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        keys = np.floor(points[:, :2] / self.cache_resolution).astype(int)
        _, selected = np.unique(keys, axis=0, return_index=True)
        for index in selected:
            key = tuple(keys[index])
            if key not in self.cache or self.cache[key][1] <= stamp_ns:
                self.cache[key] = (points[index, 2], stamp_ns)

    def is_traversed_road_hit(self, odom_xyz, stamp_ns):
        if not np.isfinite(odom_xyz).all():
            return False
        key = tuple(np.floor(np.asarray(odom_xyz[:2]) / self.cache_resolution).astype(int))
        value = self.cache.get(key)
        return value is not None and 0 <= stamp_ns - value[1] <= self.cache_ttl_ns and abs(odom_xyz[2] - value[0]) <= .06

    def _body(self, points):
        inside = np.zeros(len(points), dtype=bool)
        xx, yy = points[:, :2].T
        for first, second in zip(self.footprint, np.roll(self.footprint, 1, axis=0)):
            if first[1] == second[1]:
                continue
            crossing = first[0] + (yy - first[1]) * (second[0] - first[0]) / (second[1] - first[1])
            inside ^= ((first[1] > yy) != (second[1] > yy)) & (xx < crossing)
        return inside

    @staticmethod
    def _front_road(points, origin, resolution, elevation, safe):
        coords = (points[:, :2] - origin) / resolution
        cols, rows = coords.T
        height, width = elevation.shape
        valid = (cols >= 0) & (cols <= width - 1) & (rows >= 0) & (rows <= height - 1)
        cols = np.clip(cols, 0, width - 1)
        rows = np.clip(rows, 0, height - 1)
        col = np.minimum(cols.astype(int), width - 2)
        row = np.minimum(rows.astype(int), height - 2)
        frac_x, frac_y = cols - col, rows - row
        expected = np.zeros(len(points))
        for dy, dx, weight in ((0, 0, (1-frac_x)*(1-frac_y)), (0, 1, frac_x*(1-frac_y)),
                               (1, 0, (1-frac_x)*frac_y), (1, 1, frac_x*frac_y)):
            observed = safe[row + dy, col + dx]
            valid &= observed | (weight <= 1e-9)
            expected += weight * np.where(observed, elevation[row + dy, col + dx], 0.0)
        return valid & (np.abs(points[:, 2] - expected) <= .06)

    def filter_points_in_base3d(self, points_xyz, odom_to_base3d, stamp_ns, *, map_from_odom=None,
                                allow_terrain=True, also_guard_aligned_odom=False):
        points = np.asarray(points_xyz, dtype=float).reshape(-1, 3)
        finite = np.isfinite(points).all(axis=1)
        body = self._body(points)
        terrain = np.zeros(len(points), dtype=bool)
        stats = dict(self_removed=int(body.sum()), front_removed=0, rear_removed=0, wall_protected=0)
        if self.last_scan_ns is not None and stamp_ns < self.last_scan_ns:
            self.cache.clear()
            self.surface = None
        self.last_scan_ns = stamp_ns
        if not allow_terrain or odom_to_base3d is None:
            return body, stats
        center = np.asarray(odom_to_base3d[0][:2]) / self.cache_resolution
        radius = self.max_distance / self.cache_resolution + 1
        self.cache = {key: value for key, value in self.cache.items()
                      if stamp_ns - value[1] <= self.cache_ttl_ns and
                      abs(key[0] - center[0]) <= radius and abs(key[1] - center[1]) <= radius}
        world = transform_points(points, *odom_to_base3d)
        forward = (points[:, 0] > 0) & (np.abs(points[:, 1]) <= np.sqrt(3.0) * points[:, 0])
        front_ids = np.flatnonzero(forward & finite & ~body)
        if self.surface is not None and 0 <= stamp_ns - self.surface[-1] <= self.surface_ttl_ns and len(front_ids):
            origin, resolution, elevation, safe, pose, _ = self.surface
            rotation = (-pose[1][0], -pose[1][1], -pose[1][2], pose[1][3])
            local = transform_points(world[front_ids] - pose[0], (0., 0., 0.), rotation)
            terrain[front_ids] = self._front_road(local, origin, resolution, elevation, safe)
        rear_ids = np.flatnonzero(~forward & finite & ~body & (np.hypot(points[:, 0], points[:, 1]) <= self.max_distance))
        for index in rear_ids:
            terrain[index] = self.is_traversed_road_hit(world[index], stamp_ns)
        if self.structures is not None:
            proposed = np.flatnonzero(terrain)
            mapped = transform_points(world[proposed], *map_from_odom) if map_from_odom is not None else world[proposed]
            for index, point in zip(proposed, mapped):
                if (self.structures.near_occupied(point[:2], .15)
                        or (also_guard_aligned_odom and self.structures.near_occupied(world[index, :2], .15))):
                    terrain[index] = False
                    stats['wall_protected'] += 1
        stats['front_removed'] = int(np.count_nonzero(terrain & forward))
        stats['rear_removed'] = int(np.count_nonzero(terrain & ~forward))
        return body | terrain, stats
