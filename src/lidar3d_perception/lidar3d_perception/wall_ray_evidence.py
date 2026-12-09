"""Known vertical wall evidence from the aligned static simulation map."""

import math

import numpy as np
from scipy.ndimage import maximum_filter

from .geometry import transform_points


_RANGE_TOLERANCE_M = .03


class MappedWallRays:
    def __init__(self, grid, resolution, origin, yaw):
        self.occupied = np.asarray(grid) == 100
        self.resolution = float(resolution)
        self.origin = np.asarray(origin, dtype=float)
        if (self.occupied.ndim != 2 or not self.occupied.size or not math.isfinite(self.resolution)
                or self.resolution <= 0 or self.origin.shape != (2,) or not np.isfinite(self.origin).all()
                or not math.isfinite(yaw)):
            raise ValueError('invalid wall occupancy map')
        cosine, sine = math.cos(yaw), math.sin(yaw)
        self.rotation = np.array([[cosine, -sine], [sine, cosine]])
        halo = math.ceil(_RANGE_TOLERANCE_M / self.resolution)
        self.near_wall = maximum_filter(self.occupied, size=2 * halo + 1, mode='constant')
        active = {}
        rectangles = []
        for row_index, row in enumerate(self.occupied):
            ends = np.flatnonzero(np.diff(np.r_[False, row, False])).reshape(-1, 2)
            runs = {tuple(run) for run in ends}
            for run in active.keys() - runs:
                rectangles.append((run[0], active.pop(run), run[1], row_index))
            for run in runs - active.keys():
                active[run] = row_index
        rectangles.extend((run[0], first, run[1], len(self.occupied)) for run, first in active.items())
        self.rectangles = np.asarray(rectangles, dtype=float).reshape(-1, 4) * self.resolution

    def _local(self, points):
        return (np.asarray(points, dtype=float)[..., :2] - self.origin) @ self.rotation

    def _occupied_at(self, xy, grid):
        finite = np.isfinite(xy).all(axis=-1)
        meters = np.where(finite[..., None], xy, -self.resolution)
        cols, rows = np.floor(meters / self.resolution + 1e-10).astype(np.intp).T
        height, width = grid.shape
        valid = finite & (cols >= 0) & (rows >= 0) & (cols < width) & (rows < height)
        return valid & grid[np.clip(rows, 0, height - 1), np.clip(cols, 0, width - 1)]

    def hits(self, points):
        return self._occupied_at(self._local(points), self.occupied)

    def _range_error(self, sensor, endpoints, *, echoes_only):
        ends = self._local(endpoints)
        start = self._local(sensor)
        error = np.full(len(ends), np.inf)
        if not np.isfinite(start).all() or self.hits([sensor])[0]:
            return error
        valid = np.isfinite(endpoints).all(axis=1)
        if echoes_only:
            valid &= self._occupied_at(ends, self.near_wall)
        candidate = np.flatnonzero(valid)
        difference = ends[candidate] - start
        distance = np.linalg.norm(endpoints[candidate] - sensor, axis=1)
        moving_end = start + difference * (1. + _RANGE_TOLERANCE_M / np.maximum(distance, 1e-9))[:, None]
        ray_min = np.minimum(moving_end, start)
        ray_max = np.maximum(moving_end, start)
        moving = np.abs(difference) > 1e-12
        divisor = np.where(moving, difference, 1.)
        for xmin, ymin, xmax, ymax in self.rectangles:
            lower, upper = np.array([xmin, ymin]), np.array([xmax, ymax])
            selected = np.flatnonzero((ray_max[:, 0] >= xmin) & (ray_min[:, 0] <= xmax)
                                      & (ray_max[:, 1] >= ymin) & (ray_min[:, 1] <= ymax))
            if not len(selected):
                continue
            active = moving[selected]
            first = (lower - start) / divisor[selected]
            second = (upper - start) / divisor[selected]
            parallel_inside = ((lower + 1e-10) < start) & (start < (upper - 1e-10))
            begin = np.max(np.where(active, np.minimum(first, second), -np.inf), axis=1)
            finish = np.min(np.where(active, np.maximum(first, second), np.inf), axis=1)
            intersects = active.any(axis=1) & (active | parallel_inside).all(axis=1)
            intersects &= finish > np.maximum(begin, 0.)
            destination = candidate[selected[intersects]]
            delta = (np.maximum(begin[intersects], 0.) - 1.) * distance[selected[intersects]]
            error[destination] = np.minimum(error[destination], delta)
        return error

    def blocks(self, sensor, endpoints):
        return self._range_error(np.asarray(sensor), np.asarray(endpoints), echoes_only=False) < -_RANGE_TOLERANCE_M

    def _face_distance(self, local_xy):
        distance = np.full(len(local_xy), np.inf)
        if not len(local_xy) or not len(self.rectangles):
            return distance
        px, py = local_xy[:, 0], local_xy[:, 1]
        for xmin, ymin, xmax, ymax in self.rectangles:
            dx = np.maximum(np.maximum(xmin - px, 0.), px - xmax)
            dy = np.maximum(np.maximum(ymin - py, 0.), py - ymax)
            distance = np.minimum(distance, np.hypot(dx, dy))
        return distance

    def echoes(self, sensor, endpoints):
        sensor_arr = np.asarray(sensor)
        points = np.asarray(endpoints)
        error = self._range_error(sensor_arr, points, echoes_only=True)
        matched = np.abs(error) <= _RANGE_TOLERANCE_M
        if not len(points) or not np.isfinite(self._local(sensor_arr)).all() or self.hits([sensor_arr])[0]:
            return matched
        ends = self._local(points)
        # At shallow grazing angles, wall returns within 3 cm perpendicular to the visible
        # face can exceed 3 cm along the ray; match them unless occupied or wall-occluded.
        candidate = np.flatnonzero(~matched & np.isfinite(points).all(axis=1)
                                   & self._occupied_at(ends, self.near_wall)
                                   & ~self._occupied_at(ends, self.occupied)
                                   & ~(error < -_RANGE_TOLERANCE_M))
        if len(candidate):
            matched[candidate[self._face_distance(ends[candidate]) <= _RANGE_TOLERANCE_M]] = True
        return matched

    def returns(self, sensor, endpoints):
        """Identify mapped solid points and echoes that match the visible face."""
        return self.hits(endpoints) | self.echoes(sensor, endpoints)


def without_wall_returns(xyz, lattice):
    """Keep the full current beam lattice for visibility and FREE checks."""
    evidence = lattice.get('wall_evidence') if lattice is not None else None
    if evidence is None:
        return xyz, lattice
    points = np.asarray(xyz, dtype=float)
    if lattice.get('wall_xyz_cleaned', False) or not len(points):
        return points, lattice
    walls, pose = evidence
    source = transform_points(np.asarray(lattice['origin'])[None, :], *pose)[0]
    on_wall = walls.returns(source, transform_points(points, *pose))
    updated = lattice if 'xyz' in lattice else (lattice | {'xyz': points})
    if len(points) == len(np.asarray(updated['xyz']).reshape(-1, 3)):
        updated = updated | {'wall_scan_returns': on_wall}
    return points[~on_wall], updated
