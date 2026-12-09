"""Conservative map and depth evidence from the current organized scan."""
import numpy as np


def current_observation(lattice, fallback):
    points = np.asarray(lattice.get('xyz', fallback), dtype=float).reshape(-1, 3)
    if lattice.get('return_state') is not None:
        points = points.copy()
        points[np.asarray(lattice['return_state']).reshape(-1) != 0] = np.nan
    directions = np.asarray(lattice['directions'], dtype=float).reshape(-1, 3)
    height, width = lattice['shape']
    if points.shape != directions.shape or len(points) != height * width:
        raise ValueError('inconsistent organized terrain observation')
    return points, directions, np.asarray(lattice['origin'], dtype=float), width


def plane_hits(directions, origin, plane):
    denominator = directions[:, 2] - directions[:, :2] @ plane[:2]
    with np.errstate(divide='ignore', invalid='ignore'):
        distance = (plane[:2] @ origin[:2] + plane[2] - origin[2]) / denominator
        xy = origin[:2] + directions[:, :2] * distance[:, None]
    xy[~(distance > 0)] = np.nan
    return xy


def cell_ids(xy, grid):
    """Use -1 for nonfinite and out-of-map samples."""
    finite = np.isfinite(xy).all(axis=1)
    ij = np.floor(np.where(finite[:, None], xy - grid['origin'][:2], 0) /
                  grid['resolution']).astype(np.int64)
    inside = finite & (ij[:, 0] >= 0) & (ij[:, 0] < grid['width']) & (
        ij[:, 1] >= 0) & (ij[:, 1] < grid['height'])
    return np.where(inside, ij[:, 1] * grid['width'] + ij[:, 0], -1)


def credible_conflicts(residual, width):
    """Revoke cross-frame evidence on missing, strong or coherent bad returns."""
    z = np.asarray(residual).reshape(-1, width)
    coherent = np.zeros(z.shape, dtype=bool)
    for side in (-1, 1):
        bad = side*z > .020
        adjacent = bad[:,:-2] & bad[:,1:-1] & bad[:,2:]
        coherent[:,:-2] |= adjacent
        coherent[:,1:-1] |= adjacent
        coherent[:,2:] |= adjacent
    return (~np.isfinite(z) | (np.abs(z) >= .03) | coherent).ravel()


def mark_current_road(grid, observation, road_plane, local_bins, local_planes, config):
    points, directions, origin, width = observation
    nominal = plane_hits(directions, origin, road_plane)
    expected_cells = cell_ids(nominal, grid)
    actual_cells = cell_ids(points[:, :2], grid)
    z_residual = points[:, 2] - points[:, :2] @ road_plane[:2] - road_plane[2]
    consistent = np.isfinite(z_residual) & (np.abs(z_residual) <= .012)

    # An expected hit hidden by something closer, missing, or at a different
    # height is conflicting evidence. Use expected AND actual location for
    # below-road observations so a shifted wall cannot clear a road cell.
    blocked = expected_cells[(expected_cells >= 0) & ~consistent]
    displaced = actual_cells[(actual_cells >= 0) & np.isfinite(z_residual) &
                             ((z_residual < -.012) | (z_residual > .018))]
    n = len(grid['data'])
    veto = np.zeros(n, dtype=bool)
    veto[blocked] = True
    veto[displaced] = True
    # Use stricter per-frame disagreement for the conventional grid. For
    # revoking a manual or historical region, reject real conflicting
    # geometry without treating an isolated centimetre-scale jitter as a hazard.
    stable_veto = veto
    if config.get('record_terrain_veto', False):
        stable_veto = np.zeros(n, dtype=bool)
        conflict = credible_conflicts(z_residual, width)
        stable_veto[expected_cells[(expected_cells >= 0) & conflict]] = True
        stable_veto[actual_cells[(actual_cells >= 0) & conflict]] = True
    candidate = np.flatnonzero((expected_cells >= 0) &
                               (expected_cells == actual_cells) & consistent)
    if not len(candidate) or not len(local_bins):
        return stable_veto, np.zeros(n, dtype=bool)
    # Fitted bins are lexicographically sorted by geometry.py. Pack the
    # small signed coordinates to look up all current returns together.
    def keys(bins):
        return bins[:, 0].astype(np.int64) * (1 << 32) + bins[:, 1]

    fitted_keys = keys(local_bins)
    current_bins = np.floor(points[candidate, :2] / config['local_step']).astype(int)
    current_keys = keys(current_bins)
    index = np.minimum(np.searchsorted(fitted_keys, current_keys), len(fitted_keys) - 1)
    fits = local_planes[index]
    departure = points[candidate, 2] - np.einsum('ij,ij->i', points[candidate, :2], fits[:, :2]) - fits[:, 2]
    candidate = candidate[(fitted_keys[index] == current_keys) & (np.abs(departure) <= .012)]

    ids = actual_cells[candidate]
    count = np.bincount(ids, minlength=n)
    position = nominal[candidate]
    spans = []
    for axis in (0, 1):
        low = np.full(n, np.inf)
        high = np.full(n, -np.inf)
        np.minimum.at(low, ids, position[:, axis])
        np.maximum.at(high, ids, position[:, axis])
        spans.append(high - low)
    # Minimum longitudinal span relies on distinct nominal beam rows;
    # check the indices as well to exclude lateral arc within one row.
    row = candidate // width
    first = np.full(n, np.iinfo(np.int64).max)
    last = np.full(n, -1)
    np.minimum.at(first, ids, row)
    np.maximum.at(last, ids, row)
    free = (count >= 4) & (last > first) & (spans[0] >= .30 * grid['resolution']) & (
        spans[1] >= .40 * grid['resolution'])
    near_columns = grid['origin'][0] + (np.arange(grid['width'])+1)*grid['resolution'] <= .95+1e-8
    near_support = free & np.tile(near_columns,grid['height']) & ~stable_veto
    free[veto] = False
    values = np.asarray(grid['data'])
    values[free & (values == -1)] = 0
    grid['data'] = values.tolist()
    return stable_veto, near_support


def verify_current_bottom(detections, observation, road_plane):
    if observation is not None:
        points, directions, origin, width = observation
        residual = points[:, 2] - points[:, :2] @ road_plane[:2] - road_plane[2]
    for item in detections:
        if not item['depth_valid']:
            continue
        if observation is not None:
            center = np.asarray(item['center'][:2])
            half = np.asarray(item['size'][:2]) / 2 + .012
            indices = np.flatnonzero((residual < -.025) &
                                     np.all(np.abs(points[:, :2] - center) <= half, axis=1))
            rows, counts = np.unique(indices // width, return_counts=True)
            ids = indices[np.isin(indices // width, rows[counts >= 3])]
            if len(ids) >= 10 and len(np.unique(ids // width)) >= 3:
                bottom = points[ids]
                xy = bottom[:, :2] - center
                design = np.column_stack((xy, np.ones(len(ids))))
                fit = np.linalg.lstsq(design, bottom[:, 2], rcond=None)[0]
                plane = np.r_[fit[:2], fit[2] - fit[:2] @ center]
                footprint = plane_hits(directions[ids], origin, plane)
                if (np.isfinite(footprint).all() and
                        np.all(np.ptp(footprint, axis=0) >= [.07, .04]) and
                        np.linalg.norm(fit[:2] - road_plane[:2]) <= .20 and
                        np.percentile(np.abs(bottom[:, 2] - design @ fit), 90) <= .015):
                    continue
        # Preserve the matched region and its hazard status when depth is unproven.
        item['center'][2] += item['observed_depth'] / 2
        item['size'][2] = .025
        item.update(classification=3, depth_valid=False, observed_depth=0.)


def veto_detection_footprints(grid, veto, detections):
    # An observed risk region must also override remembered ground between
    # isolated hit cells. Keep the map's observed hazard values unchanged.
    resolution = grid['resolution']
    origin = np.asarray(grid['origin'][:2])
    limit = np.array([grid['width'], grid['height']])
    view = veto.reshape(grid['height'], grid['width'])
    for item in detections:
        outline = np.asarray(item['boundary'])[:, :2]
        lo = np.clip(np.floor((outline.min(axis=0)-origin)/resolution).astype(int), 0, limit)
        hi = np.clip(np.floor((outline.max(axis=0)-origin)/resolution).astype(int)+1, 0, limit)
        view[lo[1]:hi[1],lo[0]:hi[0]] = True
