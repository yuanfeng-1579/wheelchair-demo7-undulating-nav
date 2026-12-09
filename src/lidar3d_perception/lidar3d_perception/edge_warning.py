"""Localized single-scan warnings supported by observed road and ray geometry."""
import numpy as np
from scipy.ndimage import label, maximum_filter

from .negative import detection
from .terrain_evidence import plane_hits


def coherent_edges(points, lattice, plane, config):
    """Use coherent delayed/downward returns and nearby reference-road evidence."""
    rows, columns = lattice['shape']
    origin = np.asarray(lattice['origin'])
    directions = np.asarray(lattice['directions']).reshape(-1, 3)
    measured = np.asarray(points).reshape(-1, 3)
    expected = plane_hits(directions, origin, plane)
    dz = measured[:, 2] - measured[:, :2] @ plane[:2] - plane[2]
    advance = np.sum((measured[:, :2]-expected)*directions[:, :2], axis=1)
    road = (np.abs(dz) <= .010).reshape(rows, columns)
    projected = expected.reshape(rows, columns, 2)
    x = projected[:, :, 0]
    shifted = ((dz < -.011) & (advance > .028)).reshape(rows, columns)
    # Require a run of measured lower returns across adjacent bearings.
    coherent = np.zeros_like(shifted)
    run = shifted[:, :-2] & shifted[:, 1:-1] & shifted[:, 2:]
    coherent[:, :-2] |= run
    coherent[:, 1:-1] |= run
    coherent[:, 2:] |= run

    before = np.zeros_like(road)
    after = np.zeros_like(road)
    for offset in range(1, min(9, rows)):
        nearby = np.abs(x[offset:]-x[:-offset]) <= .34
        before[offset:] |= road[:-offset] & nearby
        after[:-offset] |= road[offset:] & nearby
    bracketed = before & after
    missing = ~np.isfinite(dz.reshape(rows, columns))
    # A partial gap can extend a measured edge; a stand-alone gap remains unknown.
    low_neighbor = maximum_filter(coherent, size=(3, 5), mode='constant')
    backed = coherent & bracketed
    evidence = backed | (missing & bracketed & low_neighbor)
    evidence &= (x >= config['x_min']) & (x <= config['x_max'])
    evidence &= np.abs(projected[:, :, 1]) <= config['y_max']
    labels, count = label(evidence, structure=np.ones((3, 3), dtype=int))
    warnings = []
    for region in range(1, count+1):
        area = labels == region
        if np.count_nonzero(area & backed) < 5:
            continue
        xy = projected[area]
        forward, width = np.ptp(xy, axis=0)
        if not (.035 <= width <= .52 and forward <= .48):
            continue
        z = xy @ plane[:2] + plane[2]
        warnings.append(detection(np.column_stack((xy, z)), np.zeros(len(z)), z, False))
    return warnings


def current_frame_warning(points, lattice, config):
    """Produce provisional hazards in the current base frame with no odometry."""
    from .geometry import _components, _seed, cell_medians, default_config, xy_groups

    c = default_config() | config
    xyz = np.asarray(points)
    good = np.isfinite(xyz).all(axis=1)
    fit = xyz[good & (xyz[:, 0] >= c['fit_x_min']) & (xyz[:, 0] <= c['x_max'])
              & (np.abs(xyz[:, 1]) <= c['fit_y_max'])]
    if len(fit) < c['min_ground_cells']:
        return False, []
    _, groups, counts = xy_groups(np.floor(fit[:, :2] / .08).astype(np.int32))
    reps = cell_medians(fit, groups, counts, minimum=2)
    if len(reps) < c['min_ground_cells']:
        return False, []
    plane, _ = _seed(reps, c | {'ransac_iterations': 45})
    if plane is None:
        return False, []
    outputs = coherent_edges(xyz, lattice, plane, c) if lattice is not None else []
    roi = fit[(fit[:, 0] >= c['x_min']) & (np.abs(fit[:, 1]) <= c['y_max'])]
    reference = roi[:, :2] @ plane[:2] + plane[2]
    residual = roi[:, 2]-reference
    candidates = np.flatnonzero((residual >= .029) & (residual <= .35))
    for cluster in _components(roi[candidates], c) if len(candidates) else []:
        ids = candidates[cluster]
        if len(ids) < 6:
            continue
        xy = roi[ids, :2]
        length, width = np.ptp(xy, axis=0)
        if max(length, width) < .035 or max(length, width) > .5 or length*width < .00025:
            continue
        item = detection(roi[ids], residual[ids], reference[ids], False)
        item.update(classification=1, observed_height=0., height_valid=False)
        outputs.append(item)
    return True, outputs
