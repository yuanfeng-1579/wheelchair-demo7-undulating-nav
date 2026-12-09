"""Offline speed advice for a swept wheelchair footprint in a registered grid."""
import math

import numpy as np


def _blocked(grid, data, lower, upper, footprint=None):
    origin = np.asarray(grid['origin'][:2])
    lo = np.floor((lower - origin) / grid['resolution']).astype(int)
    hi = np.floor((upper - origin) / grid['resolution']).astype(int)
    if np.any(lo < 0) or np.any(hi >= [grid['width'], grid['height']]):
        return 'outside_grid'
    cells = data[lo[1]:hi[1] + 1, lo[0]:hi[0] + 1]
    if footprint is not None and np.any(cells != 0):
        # The world X/Y projections have already been checked by the slice.
        # Use the other two separating axes to reject empty bbox corners.
        center, axes, half_extent = footprint
        rows, columns = np.nonzero(cells)
        positions = origin + (np.column_stack((columns, rows)) + lo + .5) * grid['resolution']
        local = (positions - center) @ axes.T
        cell_projection = grid['resolution'] / 2 * np.abs(axes).sum(axis=1)
        overlaps = np.all(np.abs(local) <= half_extent + cell_projection + 1e-10, axis=1)
        cells = cells[rows[overlaps], columns[overlaps]]
    if np.any(cells == 100):
        return 'hazard'
    if np.any(cells != 0):
        return 'unknown'
    return None


def _sweep(path, corners, resolution, oriented=False):
    """Yield conservative boxes over short pose intervals and prefix lengths."""
    radius = np.max(np.linalg.norm(corners, axis=1))

    def footprint(pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return corners @ np.array([[c, s], [-s, c]]) + pose[:2]

    local_center = (corners.min(axis=0) + corners.max(axis=0)) / 2
    local_half = corners.max(axis=0) - local_center

    def swept_box(xy, yaw, margin):
        c, s = math.cos(yaw), math.sin(yaw)
        axes = np.array([[c, s], [-s, c]])
        center = xy + local_center @ axes
        half = local_half + margin
        extent = half @ np.abs(axes)
        return center - extent, center + extent, (center, axes, half)

    left = footprint(path[0])
    if oriented:
        lower, upper, box = swept_box(path[0,:2], path[0,2], 0.)
        yield lower, upper, 0., box
    else:
        yield left.min(axis=0), left.max(axis=0), 0., None
    travelled = 0.
    for start, end in zip(path[:-1], path[1:]):
        translation = end[:2] - start[:2]
        distance = np.linalg.norm(translation)
        yaw = math.remainder(end[2] - start[2], 2 * math.pi)
        steps = max(1, math.ceil((distance + radius * abs(yaw)) / (resolution / 2)))
        # Each translated corner stays inside the endpoint box plus the
        # rotation bound. This also covers a turn with zero translation.
        padding = radius * abs(yaw) / steps
        for step in range(steps):
            ratio = (step + 1) / steps
            if oriented:
                mid = (step + .5) / steps
                # Every point on the rectangle moves within this distance
                # of the midpoint footprint during the continuous interval.
                margin = (distance / steps + padding) / 2
                lower, upper, box = swept_box(start[:2] + mid * translation, start[2] + mid * yaw, margin)
                yield lower, upper, travelled + distance * ratio, box
            else:
                right = footprint(np.r_[start[:2] + ratio * translation, start[2] + ratio * yaw])
                yield (np.minimum(left.min(axis=0), right.min(axis=0)) - padding,
                       np.maximum(left.max(axis=0), right.max(axis=0)) + padding,
                       travelled + distance * ratio, None)
                left = right
        travelled += distance


def assess_corridor(*, grid, path, current_speed, requested_speed, age_s, max_age_s,
                    reaction_s, brake_m_s2, stop_margin_m, front_m, rear_m, width_m,
                    pose_margin_m, oriented_footprint=False):
    """Return advice only. Path samples are (x, y, yaw) in the current grid frame.

    The caller must register the map and path to that frame and supply age
    including sensor and processing time. Positive speeds use metres/second.
    """
    def decision(action, reason, clearance=0., limit=0., required=None):
        return dict(action=action, reason=reason, confirmed_distance_m=float(clearance),
                    speed_limit_m_s=float(limit), stopping_distance_m=required)

    if grid is None:
        return decision('stop', 'missing_grid')
    if age_s is None or not math.isfinite(age_s) or not 0 <= age_s <= max_age_s:
        return decision('stop', 'stale_grid')
    limits = [current_speed, requested_speed, max_age_s, reaction_s, brake_m_s2,
              stop_margin_m, front_m, rear_m, width_m, pose_margin_m]
    if not np.isfinite(limits).all() or min(limits) < 0 or min(brake_m_s2, width_m) == 0:
        return decision('stop', 'invalid_parameters')

    try:
        path = np.asarray(path, dtype=float)
        if path.ndim != 2 or path.shape[1] != 3 or not len(path) or not np.isfinite(path).all():
            return decision('stop', 'invalid_path')
        resolution = grid['resolution']
        if not math.isfinite(resolution) or resolution <= 0 or min(grid['width'], grid['height']) <= 0:
            return decision('stop', 'invalid_grid')
        if len(grid['origin']) < 2 or not np.isfinite(grid['origin'][:2]).all():
            return decision('stop', 'invalid_grid')
        data = np.asarray(grid['data']).reshape(grid['height'], grid['width'])
    except (KeyError, TypeError, ValueError):
        return decision('stop', 'invalid_grid_or_path')

    half_width = width_m / 2 + pose_margin_m
    corners = np.array([[x, y] for x in (-rear_m - pose_margin_m, front_m + pose_margin_m)
                        for y in (-half_width, half_width)])
    clearance = 0.
    reason = 'path_end'
    for lower, upper, distance, footprint in _sweep(path, corners, resolution, oriented_footprint):
        blocked = _blocked(grid, data, lower, upper, footprint)
        if blocked:
            reason = blocked
            break
        clearance = distance

    response = reaction_s + age_s
    required = stop_margin_m + response * current_speed + current_speed**2 / (2 * brake_m_s2)
    usable = max(0., clearance - stop_margin_m)
    offset = brake_m_s2 * response
    limit = math.sqrt(offset**2 + 2 * brake_m_s2 * usable) - offset
    if clearance <= required or requested_speed == 0:
        return decision('stop', reason, clearance, 0., required)
    if requested_speed > limit:
        return decision('slow', reason, clearance, limit, required)
    return decision('continue', reason, clearance, requested_speed, required)
