"""Keep measured terrain cells in an odometry frame for a bounded time."""
import numpy as np
from math import ceil, cos, floor, isfinite, sin

from lidar3d_perception.geometry import transform_points


def build_local_mark_points(center, size_xy, padding, use_detection_z=False):
    center_x, center_y, center_z = center
    height = center_z if use_detection_z else 0.1
    if not isfinite(height):
        return []
    size_x, size_y = (extent + 2 * padding for extent in size_xy)
    steps_x, steps_y = max(1, ceil(size_x / .025)), max(1, ceil(size_y / .025))
    return [(center_x + size_x * (row / steps_x - .5), center_y + size_y * (column / steps_y - .5), height)
            for row in range(steps_x + 1) for column in range(steps_y + 1)]


def stone_mark_has_height_evidence(observed_height, valid, minimum):
    return minimum <= 0.0 or (valid and isfinite(observed_height) and observed_height >= minimum)


class MappedStructures:
    """Associate a compact positive return with existing occupied map geometry."""
    def __init__(self, grid, resolution, origin, yaw):
        self.occupied = np.asarray(grid) == 100
        self.resolution = resolution
        self.origin = origin
        c, s = cos(yaw), sin(yaw)
        self.rotation = np.array([[c,-s],[s,c]])

    def near_occupied(self, point, margin):
        x, y = (np.asarray(point)-self.origin) @ self.rotation / self.resolution
        radius = margin/self.resolution
        height, width = self.occupied.shape
        xl, xh = max(0,floor(x-radius)), min(width,ceil(x+radius))
        yl, yh = max(0,floor(y-radius)), min(height,ceil(y+radius))
        if xl>=xh or yl>=yh:
            return False
        rows, cols = np.nonzero(self.occupied[yl:yh,xl:xh])
        dx = np.maximum(np.abs(cols+xl+.5-x)-.5,0.)
        dy = np.maximum(np.abs(rows+yl+.5-y)-.5,0.)
        return bool(np.any(dx*dx+dy*dy <= radius*radius))

    def contains_return(self, center, corners):
        # A separate stone beside the wall or a return projecting appreciably
        # into the aisle must still be considered by the terrain layer.
        return self.near_occupied(center,.04) and all(self.near_occupied(p,.18) for p in corners)

    def aligned_risk_policy(self, outline):
        footprint = np.asarray(outline)
        if not np.isfinite(footprint).all() or not any(self.near_occupied(point, .025) for point in footprint):
            return 'keep'
        if all(self.near_occupied(point, .065) for point in footprint):
            return 'duplicate'
        return 'unpadded'

    def visible_free_mask(self, points_xy, sensor_xy):
        """Reject points on or behind an occupied static wall along the 2D line of sight."""
        pts = np.asarray(points_xy, dtype=float)
        if not len(pts):
            return np.zeros(0, dtype=bool)
        start = (np.asarray(sensor_xy, dtype=float) - self.origin) @ self.rotation / self.resolution
        if not np.isfinite(start).all():
            return np.ones(len(pts), dtype=bool)
        height, width = self.occupied.shape
        ends = (pts - self.origin) @ self.rotation / self.resolution
        keep = np.isfinite(ends).all(axis=1)
        # Reject points directly inside an occupied map cell.
        end_cols = np.floor(np.where(keep, ends[:, 0], -1.0)).astype(int)
        end_rows = np.floor(np.where(keep, ends[:, 1], -1.0)).astype(int)
        in_grid = keep & (end_cols >= 0) & (end_cols < width) & (end_rows >= 0) & (end_rows < height)
        on_wall = np.zeros(len(pts), dtype=bool)
        on_wall[in_grid] = self.occupied[end_rows[in_grid], end_cols[in_grid]]
        keep &= ~on_wall
        # Step along each ray from sensor to point at half-cell spacing to detect wall crossings.
        for idx in np.flatnonzero(keep):
            delta = ends[idx] - start
            steps = max(1, int(ceil(float(np.hypot(delta[0], delta[1])) * 2.0)))
            ts = np.linspace(0.0, 1.0, steps + 1)
            ray_x = np.floor(start[0] + ts * delta[0]).astype(int)
            ray_y = np.floor(start[1] + ts * delta[1]).astype(int)
            valid = (ray_x >= 0) & (ray_x < width) & (ray_y >= 0) & (ray_y < height)
            if np.any(valid) and np.any(self.occupied[ray_y[valid], ray_x[valid]]):
                keep[idx] = False
        return keep


class TerrainCache:
    confirmation_window_ns = 300_000_000

    def __init__(self, retention_s, resolution=.04):
        if retention_s<=0 or resolution<=0:
            raise ValueError('positive terrain retention and resolution required')
        self.lifetime_ns=int(retention_s*1e9)
        self.resolution=resolution
        self.cells={}
        self.candidates={}
        self.last_clock_ns=None

    def remember(self, points, translation, rotation, stamp_ns, *, confirmation_group=None):
        if not points:
            return
        world=transform_points(points,translation,rotation)
        finite=world[np.isfinite(world).all(axis=1)]
        keys=np.unique(np.floor(finite[:,:2]/self.resolution).astype(int),axis=0)
        for i,j in keys:
            key=(i,j)
            if confirmation_group is not None:
                candidate=(confirmation_group,key)
                previous=self.candidates.get(candidate)
                if previous is not None and stamp_ns<=previous:
                    continue
                self.candidates[candidate]=stamp_ns
                if previous is None or stamp_ns-previous>self.confirmation_window_ns:
                    continue
            self.cells[key]=max(stamp_ns,self.cells.get(key,0))

    def points(self, now_ns):
        if self.last_clock_ns is not None and now_ns<self.last_clock_ns:
            self.cells.clear()
            self.candidates.clear()
        self.last_clock_ns=now_ns
        candidate_cutoff=now_ns-self.confirmation_window_ns
        self.candidates={cell:stamp for cell,stamp in self.candidates.items()
                          if candidate_cutoff<=stamp<=now_ns}
        cutoff=now_ns-self.lifetime_ns
        self.cells={cell:stamp for cell,stamp in self.cells.items() if cutoff<=stamp<=now_ns}
        return [((i+.5)*self.resolution,(j+.5)*self.resolution,.1) for i,j in self.cells]
