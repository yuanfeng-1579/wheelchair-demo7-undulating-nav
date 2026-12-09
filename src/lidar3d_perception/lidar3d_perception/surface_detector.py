"""Shared target and current-frame evidence extraction from a local surface."""

import time

import numpy as np
from scipy.ndimage import label, maximum_filter

from .geometry import _components, default_config, transform_points, xy_groups
from .negative import detection, empty_grid, mark, merge_regions
from .terrain_evidence import cell_ids, current_observation, veto_detection_footprints


def surface_backend(name):
    if name == 'baseline_planar':
        from .geometry import detect_points
        return detect_points
    if name == 'local_surface':
        from .local_surface import detect_local_surface
        return detect_local_surface
    if name == 'patchworkpp_local':
        from .patchwork_local_backend import detect_patchwork_local
        return detect_patchwork_local
    if name == 'tatos_curvature':
        from .tatos_surface import detect_tatos_curvature
        return detect_tatos_curvature
    raise ValueError(f'unknown surface backend: {name}')


def _compact(points, ids, settings, minimum_points):
    if not len(ids):
        return
    for cluster in _components(points[ids], settings):
        if len(cluster) >= minimum_points:
            yield ids[cluster]


def _stones(points, residual, reference, roi, settings):
    ids = np.flatnonzero(roi & (residual >= settings['positive_threshold']))
    group_settings = settings | {'voxel': min(settings['voxel'], 0.0125)}
    for group in _compact(points, ids, group_settings, min(4, settings['min_cluster_points'])):
        hits = points[group]
        height = float(np.percentile(residual[group], 95))
        span = np.ptp(hits[:, :2], axis=0)
        if (len(group) < settings['min_cluster_points']
                and (span.min() < 0.035 or np.min(residual[group]) < 0.040)):
            continue
        if (height < settings['min_height'] or not settings['min_horizontal_extent'] <= span.max() <= 0.48
                or np.prod(span) < 0.00015):
            continue
        if (settings.get('surface_recheck_shallow_ridges', False) and height < 0.040
                and span[0] < 0.035 and span[1] > max(0.060, 3.0 * span[0])):
            continue
        ground_span = np.ptp(reference[group])
        if ground_span > 0.02 and np.median(residual[group]) < settings['positive_threshold'] + 0.004:
            continue
        item = detection(hits, residual[group], reference[group], False)
        item['center'][2] += height / 2
        item['size'][2] = height
        item.update(classification=1, observed_height=height, height_valid=True)
        yield item


def _pit_candidates(points, residual, reference, roi, settings):
    ids = np.flatnonzero(roi)
    if not len(ids):
        return []
    _, inv, counts = xy_groups(np.floor(points[ids, :2] / 0.05).astype(np.int32))
    below = residual[ids] < -settings.get('surface_pit_threshold', 0.021)
    coherent = np.bincount(inv, weights=below, minlength=len(counts)) >= 0.65 * counts
    selected = ids[below & coherent[inv]]
    results = []
    for group in _compact(points, selected, settings, 6):
        span = np.ptp(points[group, :2], axis=0)
        if span.max() < 0.060 or span.max() > 0.7:
            continue
        results.append(detection(points[group], residual[group], reference[group], False))
    return results


def _select_rays_for_roi(directions, origin, settings):
    x_positive = directions[:, 0] > 1e-8
    x0, x1 = settings['x_min'], settings['x_max']
    times = (np.array([x0, x1]) - origin[0]) / np.where(x_positive, directions[:, 0], 1.0)[:, None]
    limits = origin[1] + times * directions[:, 1, None]
    return (x_positive & (limits.min(axis=1) <= settings['y_max'] + 0.05)
            & (limits.max(axis=1) >= -settings['y_max'] - 0.05))


def _beam_evidence(surface, observation, settings, fast_only):
    points, directions, origin, columns = observation
    z_ref, normals, residual, support = surface.query_surface(points)
    expected = np.full_like(points, np.nan)
    roi_rays = _select_rays_for_roi(directions, origin, settings)
    close = roi_rays & support & (np.abs(residual) <= 0.010)
    divisor = np.einsum('ij,ij->i', normals[close], directions[close])
    nonparallel = np.abs(divisor) >= 0.08
    ids = np.flatnonzero(close)[nonparallel]
    adjusted = points[ids] - residual[ids, None] * directions[ids] / divisor[nonparallel, None]
    check_ref, check_support = surface._query_height(adjusted[:, :2])
    reliable = check_support & (np.abs(adjusted[:, 2] - check_ref) <= 0.0015)
    expected[ids[reliable]] = adjusted[reliable]
    measured = np.isfinite(points).all(axis=1)
    to_cast = roi_rays & ~np.isfinite(expected[:, 0])
    if fast_only:
        suspicious = ((residual < -0.016) | ~measured).reshape(-1, columns)
        to_cast &= maximum_filter(suspicious, size=(3, 3), mode='constant').ravel()
    expected[to_cast] = surface.ray_surface_hits(directions[to_cast], origin)[0]
    return expected, z_ref, residual, support


def _pit_edges(points, expected, directions, residual, supported, columns, settings, *, wall_blocked=None):
    advance = np.sum((points[:, :2] - expected[:, :2]) * directions[:, :2], axis=1)
    if wall_blocked is not None:
        supported = supported & ~wall_blocked
    delayed = (advance > 0.027) & supported & (residual < -0.016)
    if settings.get('surface_localized_pit_edges', False):
        shape = (-1, columns)
        shoulder = (supported & (np.abs(residual) <= 0.008) & (np.abs(advance) <= 0.035)).reshape(shape)
        lateral = expected[:, 1].reshape(shape)
        indices = np.arange(columns)[None, :]
        left = np.maximum.accumulate(np.where(shoulder, indices, -1), axis=1)
        right = np.minimum.accumulate(np.where(shoulder, indices, columns)[:, ::-1], axis=1)[:, ::-1]
        left_span = np.abs(lateral - np.take_along_axis(lateral, np.maximum(left, 0), axis=1))
        right_span = np.abs(lateral - np.take_along_axis(lateral, np.minimum(right, columns - 1), axis=1))
        bracket = (left >= 0) & (right < columns) & (left_span <= 0.18) & (right_span <= 0.18)
        delayed |= supported & (residual < -0.010) & (advance > 0.095) & bracket.ravel()
    delayed = delayed.reshape(-1, columns)
    road = (supported & (np.abs(residual) <= 0.014)).reshape(-1, columns)
    expected_x = expected[:, 0].reshape(-1, columns)
    beside = delayed[:, :-2] & delayed[:, 1:-1] & delayed[:, 2:]
    coherent = np.zeros_like(delayed)
    for offset in range(3):
        coherent[:, offset:offset + beside.shape[1]] |= beside
    before, after = np.zeros_like(delayed), np.zeros_like(delayed)
    for offset in range(1, min(10, len(before))):
        nearby = np.abs(expected_x[offset:] - expected_x[:-offset]) <= 0.45
        before[offset:] |= road[:-offset] & nearby
        after[:-offset] |= road[offset:] & nearby
    measured = coherent & before & after
    near_measured = maximum_filter(measured, size=(3, 5), mode='constant')
    missing = ~np.isfinite(points[:, 2])
    if wall_blocked is not None:
        missing &= ~wall_blocked
    missing = missing.reshape(-1, columns)
    bracketed = before & after
    missing_run = missing.copy()
    missing_run[1:] |= missing[:-1]
    missing_run[:-1] |= missing[1:]
    missing_run &= missing
    adjacent_gap = np.zeros_like(missing)
    adjacent_gap[:, 1:-1] = missing_run[:, :-2] & missing_run[:, 1:-1] & missing_run[:, 2:]
    candidate = measured | (bracketed & missing & (near_measured | adjacent_gap))
    candidate &= (expected_x >= settings['x_min']) & (expected_x <= settings['x_max'])
    candidate &= np.abs(expected[:, 1].reshape(-1, columns)) <= settings['y_max']
    labels, count = label(candidate, structure=np.ones((3, 3), dtype=bool))
    results = []
    for region in range(1, count + 1):
        mask = labels == region
        if np.count_nonzero(mask) < 6:
            continue
        xyz = expected[mask.ravel()]
        length, width = np.ptp(xyz[:, :2], axis=0)
        if length <= 0.48 and 0.035 <= width <= 0.52:
            results.append(detection(xyz, np.zeros(len(xyz)), xyz[:, 2], False))
    return results


def verify_current_bottom(detections, observation, surface, reference, residual):
    points, _, _, columns = observation
    for item in detections:
        center = np.asarray(item['center'][:2])
        half = np.asarray(item['size'][:2]) / 2 + 0.025
        ids = np.flatnonzero((residual < -0.025) & (np.abs(points[:, :2] - center) <= half).all(axis=1))
        rows, counts = np.unique(ids // columns, return_counts=True)
        ids = ids[np.isin(ids // columns, rows[counts >= 3])]
        if len(ids) < 10 or len(np.unique(ids // columns)) < 3:
            continue
        hits = points[ids]
        if np.any(np.ptp(hits[:, :2], axis=0) < (0.07, 0.04)):
            continue
        design = np.column_stack((hits[:, :2] - center, np.ones(len(ids))))
        coef = np.linalg.lstsq(design, hits[:, 2], rcond=None)[0]
        _, normal, _, supported = surface.query_surface(np.array([[*center, 0.0]]))
        if not supported[0] or np.linalg.norm(coef[:2] + normal[0, :2] / normal[0, 2]) > 0.20:
            continue
        if np.percentile(np.abs(hits[:, 2] - design @ coef), 90) > 0.015:
            continue
        confirmed = detection(hits, residual[ids], reference[ids], True)
        item.update(classification=2, depth_valid=True, observed_depth=confirmed['observed_depth'],
                    center=[*item['center'][:2], confirmed['center'][2]],
                    size=[*item['size'][:2], confirmed['size'][2]], confidence=confirmed['confidence'])


def _mark_road(grid, expected, points, residual, columns):
    count = len(grid['data'])
    nominal, actual = cell_ids(expected[:, :2], grid), cell_ids(points[:, :2], grid)
    consistent = np.abs(residual) <= 0.012
    veto = np.zeros(count, dtype=bool)
    veto[nominal[(nominal >= 0) & ~consistent]] = True
    veto[actual[(actual >= 0) & (np.abs(residual) > 0.018)]] = True
    selected = np.flatnonzero((nominal >= 0) & (nominal == actual) & consistent)
    ids = actual[selected]
    total = np.bincount(ids, minlength=count)
    first, last = np.full(count, np.iinfo(np.int64).max), np.full(count, -1)
    np.minimum.at(first, ids, selected // columns)
    np.maximum.at(last, ids, selected // columns)
    bounds = []
    for axis in (0, 1):
        low, high = np.full(count, np.inf), np.full(count, -np.inf)
        np.minimum.at(low, ids, expected[selected, axis])
        np.maximum.at(high, ids, expected[selected, axis])
        bounds.append(high - low)
    free = ((total >= 4) & (last > first) & ~veto & (bounds[0] >= 0.30 * grid['resolution'])
            & (bounds[1] >= 0.40 * grid['resolution']))
    return veto, free


def _surface_hazards(surface, points, residual, detections):
    mask = np.zeros(surface.elevation.shape, dtype=bool)
    risky = points[np.isfinite(residual) & (np.abs(residual) >= 0.03)]
    cells = np.rint((risky[:, :2] - (surface.origin_x, surface.origin_y)) / surface.resolution).astype(np.int64)
    width_height = np.array(mask.shape[::-1])
    cells = cells[((cells >= 0) & (cells < width_height)).all(axis=1)]
    coords, _, counts = xy_groups(cells.astype(np.int32))
    mask[coords[counts >= 2, 1], coords[counts >= 2, 0]] = True
    for item in detections:
        coords = (np.asarray(item['boundary'])[:, :2] - (surface.origin_x, surface.origin_y)) / surface.resolution
        low = np.clip(np.floor(coords.min(axis=0)).astype(int), 0, width_height)
        high = np.clip(np.ceil(coords.max(axis=0)).astype(int) + 1, 0, width_height)
        mask[low[1]:high[1], low[0]:high[0]] = True
    return mask


def detect_with_surface(xyz, surface, planes, config=None, lattice=None):
    start = time.perf_counter()
    settings = default_config() | (config or {})
    points = np.asarray(xyz, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('XYZ must be an Nx3 array')
    result = dict(reference_reliable=surface is not None, planes=planes, detections=[], road_surface=surface,
                  processing_ms=0.0, valid_input_points=np.count_nonzero(np.isfinite(points).all(axis=1)))
    if settings['enable_negative']:
        result['risk_grid'] = empty_grid(settings)
    if surface is None:
        result['processing_ms'] = 1000 * (time.perf_counter() - start)
        return result
    full = points
    points = points[np.isfinite(points).all(axis=1)]
    reference, _, residual, support = surface.query_surface(points)
    roi = (support & (points[:, 0] >= settings['x_min']) & (points[:, 0] <= settings['x_max'])
           & (np.abs(points[:, 1]) <= settings['y_max']))
    wall_evidence = lattice.get('wall_evidence') if lattice is not None else None
    detections = list(_stones(points, residual, reference, roi, settings))
    if settings['enable_negative']:
        grid = result['risk_grid']
        negative = _pit_candidates(points, residual, reference, roi, settings)
        fast = settings.get('surface_early_only', False)
        observation = current_observation(lattice, full) if lattice is not None else None
        if observation is not None:
            scan_points, directions, origin, columns = observation
            expected, heights, scan_residual, observed = _beam_evidence(surface, observation, settings, fast)
            blocked = None
            if wall_evidence is not None:
                walls, pose = wall_evidence
                source = transform_points(origin[None, :], *pose)[0]
                nominal = transform_points(expected, *pose)
                scan_returns = lattice.get('wall_scan_returns')
                if scan_returns is None or len(scan_returns) != len(scan_points):
                    scan_returns = walls.returns(source, transform_points(scan_points, *pose))
                blocked = walls.blocks(source, nominal) | walls.hits(nominal) | scan_returns
                scan_residual = np.where(blocked, np.nan, scan_residual)
            negative.extend(_pit_edges(scan_points, expected, directions, scan_residual, observed, columns, settings,
                                       wall_blocked=blocked))
            if not fast:
                verify_current_bottom(negative, observation, surface, heights, scan_residual)
        detections.extend(merge_regions(negative))
        if observation is not None and not fast:
            veto, free = _mark_road(grid, expected, scan_points, scan_residual, columns)
            if blocked is not None:
                for xy in (expected[blocked, :2], scan_points[blocked, :2]):
                    cells = cell_ids(xy, grid)
                    veto[cells[cells >= 0]] = True
            veto_detection_footprints(grid, veto, detections)
            values = np.asarray(grid['data'])
            values[free & ~veto] = 0
            grid['data'] = values.tolist()
            if settings.get('record_terrain_veto', False):
                result['terrain_veto'] = veto
                result['nearfield_observation'] = dict(grid)
        for item in detections:
            mark(grid, np.array(item['boundary'])[:, :2], 100)
    result['detections'] = detections
    result['road_surface_hazard'] = _surface_hazards(surface, points, residual, detections)
    result['processing_ms'] = 1000 * (time.perf_counter() - start)
    return result
