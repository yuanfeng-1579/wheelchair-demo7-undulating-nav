"""Shared supported height field; array rows are y, columns are x."""

from array import array
from dataclasses import dataclass

import numpy as np


@dataclass
class LocalSurfaceModel:
    origin_x: float
    origin_y: float
    resolution: float
    elevation: np.ndarray
    normals: np.ndarray
    slope: np.ndarray
    curvature: np.ndarray
    supported: np.ndarray
    fast_queries: bool = False

    def _interpolation(self, xy):
        height, width = self.elevation.shape
        coords = (xy - (self.origin_x, self.origin_y)) / self.resolution
        inside = (np.isfinite(coords).all(axis=-1) & (coords >= -1e-9).all(axis=-1)
                  & (coords <= np.array([width - 1, height - 1]) + 1e-9).all(axis=-1))
        coords = np.clip(np.where(inside[..., None], coords, 0.0), 0.0, [width - 1, height - 1])
        indices = np.minimum(coords.astype(np.intp), [width - 2, height - 2])
        cols, rows = indices[..., 0], indices[..., 1]
        frac_x, frac_y = (coords - indices).transpose((-1,) + tuple(range(coords.ndim - 1)))
        samples = (rows[..., None] + [0, 0, 1, 1], cols[..., None] + [0, 1, 0, 1])
        weights = np.stack(((1 - frac_x) * (1 - frac_y), frac_x * (1 - frac_y),
                            (1 - frac_x) * frac_y, frac_x * frac_y), axis=-1)
        return samples, weights, inside

    def _fast_interpolation(self, xy, need_normals):
        xy = np.asarray(xy, dtype=float)
        height, width = self.elevation.shape
        xx = (xy[..., 0] - self.origin_x) / self.resolution
        yy = (xy[..., 1] - self.origin_y) / self.resolution
        valid = ((xx >= -1e-9) & (xx <= width - 1 + 1e-9)
                 & (yy >= -1e-9) & (yy <= height - 1 + 1e-9))
        xx = np.clip(np.where(valid, xx, 0.0), 0.0, width - 1)
        yy = np.clip(np.where(valid, yy, 0.0), 0.0, height - 1)
        cols = np.minimum(xx.astype(np.intp), width - 2)
        rows = np.minimum(yy.astype(np.intp), height - 2)
        frac_x, frac_y = xx - cols, yy - rows
        complement_x, complement_y = 1 - frac_x, 1 - frac_y
        z_ref = np.zeros_like(frac_x)
        normal = np.zeros((*frac_x.shape, 3)) if need_normals else None
        for row, col, weight_x, weight_y in (
            (rows, cols, complement_x, complement_y),
            (rows, cols + 1, frac_x, complement_y),
            (rows + 1, cols, complement_x, frac_y),
            (rows + 1, cols + 1, frac_x, frac_y),
        ):
            weights = weight_x * weight_y
            heights = self.elevation[row, col]
            observed = self.supported[row, col] & np.isfinite(heights)
            if normal is not None:
                normals = self.normals[row, col]
                observed &= (np.isfinite(normals[..., 0]) & np.isfinite(normals[..., 1])
                             & np.isfinite(normals[..., 2]))
                normals = np.where(observed[..., None], normals, 0.0)
                normal += normals * weights[..., None]
            valid &= observed | (weights <= 1e-10)
            z_ref += np.where(observed, heights, 0.0) * weights
        return z_ref, normal, valid

    def _query_height(self, xy):
        if self.fast_queries:
            z_ref, _, valid = self._fast_interpolation(xy, False)
            return np.where(valid, z_ref, np.nan), valid
        samples, weights, inside = self._interpolation(xy)
        heights = self.elevation[samples]
        observed = self.supported[samples] & np.isfinite(heights)
        valid = inside & np.all(observed | (weights <= 1e-10), axis=-1)
        z_ref = np.sum(np.where(observed, heights, 0.0) * weights, axis=-1)
        return np.where(valid, z_ref, np.nan), valid

    def query_surface(self, points):
        """Return elevation, unit normals, signed tangent distance and support."""
        points = np.asarray(points, dtype=float)
        if self.fast_queries:
            z_ref, normal, valid = self._fast_interpolation(points[..., :2], True)
            valid &= np.isfinite(points[..., 2])
        else:
            samples, weights, inside = self._interpolation(points[..., :2])
            heights, normals = self.elevation[samples], self.normals[samples]
            observed = self.supported[samples] & np.isfinite(heights) & np.isfinite(normals).all(axis=-1)
            valid = inside & np.isfinite(points[..., 2]) & np.all(observed | (weights <= 1e-10), axis=-1)
            z_ref = np.sum(np.where(observed, heights, 0.0) * weights, axis=-1)
            normal = np.sum(np.where(observed[..., None], normals, 0.0) * weights[..., None], axis=-2)
        lengths = np.linalg.norm(normal, axis=-1)
        valid &= lengths > 0.0
        normal /= np.where(lengths > 0, lengths, 1.0)[..., None]
        signed_dist = (points[..., 2] - z_ref) * normal[..., 2]
        return (np.where(valid, z_ref, np.nan), np.where(valid[..., None], normal, np.nan),
                np.where(valid, signed_dist, np.nan), valid)

    def ray_surface_hits(self, directions, origin):
        """Find the first supported crossing on each forward half-ray."""
        directions = np.asarray(directions, dtype=float)
        origin = np.asarray(origin, dtype=float)
        hits = np.full_like(directions, np.nan)
        valid = np.zeros(len(directions), dtype=bool)
        observed = self.elevation[self.supported & np.isfinite(self.elevation)]
        if not observed.size or not np.isfinite(origin).all():
            return hits, valid
        height, width = self.elevation.shape
        lower = np.array([self.origin_x, self.origin_y, observed.min() - 0.001])
        upper = np.array([self.origin_x + (width - 1) * self.resolution,
                          self.origin_y + (height - 1) * self.resolution, observed.max() + 0.001])
        moving = np.abs(directions) > 1e-12
        divisor = np.where(moving, directions, 1.0)
        dist_lower, dist_upper = (lower - origin) / divisor, (upper - origin) / divisor
        enter = np.maximum(np.max(np.where(moving, np.minimum(dist_lower, dist_upper), -np.inf), axis=1), 1e-8)
        leave = np.min(np.where(moving, np.maximum(dist_lower, dist_upper), np.inf), axis=1)
        intersects = (np.isfinite(directions).all(axis=1) & moving.any(axis=1) & (enter < leave)
                      & ((moving | ((origin >= lower) & (origin <= upper)))).all(axis=1))
        candidates = np.flatnonzero(intersects)
        for start in range(0, len(candidates), 256):
            indices = candidates[start:start + 256]
            ray = directions[indices]
            span = leave[indices] - enter[indices]
            intervals = max(1, int(np.ceil(np.max(span * np.abs(ray[:, :2]).max(axis=1))
                                           / (0.45 * self.resolution))))
            samples = enter[indices, None] + span[:, None] * np.linspace(0, 1, intervals + 1)
            locations = origin + samples[..., None] * ray[:, None, :]
            height_ref, supported = self._query_height(locations[..., :2])
            error = locations[..., 2] - height_ref
            first, second = error[:, :-1], error[:, 1:]
            crosses = (supported[:, :-1] & supported[:, 1:]
                       & ((first <= 0) != (second <= 0)) & (np.abs(first - second) > 1e-12))
            selected = np.flatnonzero(crosses.any(axis=1))
            if not selected.size:
                continue
            step = crosses[selected].argmax(axis=1)
            found_indices = indices[selected]
            ray = ray[selected]
            near, far = samples[selected, step], samples[selected, step + 1]
            near_negative = error[selected, step] <= 0
            continuous = np.ones(len(selected), dtype=bool)
            for _ in range(10):
                mid = (near + far) / 2
                locations = origin + mid[:, None] * ray
                height_ref, supported = self._query_height(locations[:, :2])
                continuous &= supported
                same_side = (locations[:, 2] <= height_ref) == near_negative
                near, far = np.where(same_side, mid, near), np.where(same_side, far, mid)
            found_indices = found_indices[continuous]
            hits[found_indices] = origin + ((near + far) / 2)[continuous, None] * ray[continuous]
            valid[found_indices] = True
        return hits, valid


def to_road_surface_msg(surface, header, hazard_mask=None):
    from lidar3d_interfaces.msg import RoadSurfaceGrid

    height, width = surface.elevation.shape
    if hazard_mask is None:
        hazard_mask = np.zeros((height, width), dtype=np.uint8)
    elif np.shape(hazard_mask) != (height, width):
        raise ValueError('hazard mask must have the grid shape')
    return RoadSurfaceGrid(header=header, resolution=float(surface.resolution), width=width, height=height,
                           origin_x=float(surface.origin_x), origin_y=float(surface.origin_y),
                           elevation=array('f', surface.elevation.ravel()), slope=array('f', surface.slope.ravel()),
                           supported=array('B', surface.supported.astype(np.uint8).ravel()),
                           hazard=array('B', np.asarray(hazard_mask, dtype=np.uint8).ravel()))
