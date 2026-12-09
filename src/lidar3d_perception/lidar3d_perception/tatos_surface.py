"""Independent TA-TOS-style height field; no upstream source is used."""

import time

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.sparse import coo_matrix, eye
from scipy.sparse.linalg import factorized

from .geometry import cell_medians, default_config, xy_groups
from .local_surface import describe_planes, ground_representatives, surface_axes, surface_from_fields
from .surface_detector import detect_with_surface


def _coarse_observations(xyz, cell, gx, gy, min_points):
    _, reps, _ = ground_representatives(xyz, 0.05)
    bins = np.rint((reps[:, :2] - (gx[0, 0], gy[0, 0])) / cell).astype(np.int32)
    coords, inv, counts = xy_groups(bins)
    seeds = cell_medians(reps, inv, counts, minimum=min_points)
    observed_ids = np.flatnonzero(counts >= min_points)
    order = np.argsort(inv, kind='stable')
    offsets = np.r_[0, np.cumsum(counts)]
    values = np.zeros(gx.shape)
    weights = np.zeros(gx.shape)
    rng = np.random.default_rng(628)
    for index, median in zip(observed_ids, seeds):
        col, row = coords[index]
        group = reps[order[offsets[index]:offsets[index + 1]]]
        target = np.array([gx[row, col], gy[row, col]])
        value = median[2]
        if len(group) >= 6:
            sample = group[rng.integers(0, len(group), size=(16, 3))]
            normal = np.cross(sample[:, 1] - sample[:, 0], sample[:, 2] - sample[:, 0])
            valid = (np.abs(normal[:, 2]) > 0.0001) & (np.linalg.norm(normal[:, :2], axis=1) <= 0.45*np.abs(normal[:, 2]))
            if valid.any():
                grad = -normal[valid, :2] / normal[valid, 2, None]
                base = sample[valid, 0]
                deviations = group[:, 2] - (base[:, 2, None]
                             + np.einsum('ijk,ik->ij', group[:, :2] - base[:, None, :2], grad))
                support = np.abs(deviations) <= 0.016
                best = np.argmax(support.sum(axis=1))
                if support[best].sum() >= max(5, 0.60*len(group)):
                    design = np.column_stack((group[support[best], :2] - target, np.ones(support[best].sum())))
                    coef = np.linalg.lstsq(design, group[support[best], 2], rcond=None)[0]
                    if np.linalg.norm(coef[:2]) <= 0.45:
                        value = coef[2]
        values[row, col] = value
        weights[row, col] = min(1.0, len(group) / 8)
    return values, weights


def _difference_operator(observed):
    index = np.full(observed.shape, -1)
    index[observed] = np.arange(np.count_nonzero(observed))
    along = np.stack((index[:, :-2], index[:, 1:-1], index[:, 2:]), axis=-1).reshape(-1, 3)
    across = np.stack((index[:-2, :], index[1:-1, :], index[2:, :]), axis=-1).reshape(-1, 3)
    triple = np.concatenate((along, across))
    triple = triple[(triple >= 0).all(axis=1)]
    rows = np.repeat(np.arange(len(triple)), 3)
    return coo_matrix((np.tile([1., -2., 1.], len(triple)), (rows, triple.ravel())),
                      shape=(len(triple), np.count_nonzero(observed))).tocsr()


def _solve(observed, weights, design, diff, kappa, delta):
    start = time.perf_counter()
    estimate = observed.copy()
    raw_diff = diff @ observed
    initial = float(np.abs(raw_diff).max(initial=0.0))
    if diff.shape[0] == 0:
        return estimate, dict(solver_ms=0.0, iterations=0, max_second_diff=0.0, initial_max_second_diff=0.0,
                              converged=True, feasibility_scale=1.0)
    rho, smoothness = 1.0, 0.17
    diff_t = diff.T.tocsc()
    system = eye(len(estimate), format='csc') * rho + (smoothness + rho) * (diff_t @ diff)
    update = factorized(system.tocsc())
    local = np.zeros_like(estimate)
    curvature = np.clip(raw_diff, -kappa, kappa)
    dual_local, dual_curv = np.zeros_like(local), np.zeros_like(curvature)
    ratio = weights / rho
    converged = False
    for iteration in range(1, 81):
        estimate = update(rho*(observed + local - dual_local) + rho*(diff_t @ (curvature - dual_curv)))
        candidate = estimate - observed + dual_local
        new_local = np.where(np.abs(candidate) <= (1 + ratio)*delta, candidate/(1 + ratio),
                             candidate - ratio*delta*np.sign(candidate))
        departure = diff @ estimate
        new_curvature = np.clip(departure + dual_curv, -kappa, kappa)
        primal_l, primal_d = estimate - observed - new_local, departure - new_curvature
        dual_local += primal_l
        dual_curv += primal_d
        error = max(np.max(np.abs(primal_l)), np.max(np.abs(primal_d)),
                    np.max(np.abs(new_local - local)), np.max(np.abs(new_curvature - curvature)))
        local, curvature = new_local, new_curvature
        if error <= 2e-5:
            converged = True
            break
    largest = np.abs(diff @ estimate).max(initial=0.)
    scale = min(1.0, kappa / largest) if largest > 0.0 else 1.0
    if scale < 1.0:
        affine = design @ np.linalg.lstsq(design, estimate, rcond=None)[0]
        estimate = affine + (estimate - affine) * scale
    return estimate, dict(solver_ms=1000 * (time.perf_counter() - start), iterations=iteration,
                          max_second_diff=float(np.abs(diff @ estimate).max(initial=0.0)),
                          initial_max_second_diff=initial, converged=converged, feasibility_scale=float(scale))


def fit_tatos_surface(xyz, config=None):
    settings = default_config() | (config or {})
    cell = float(settings.get('tatos_cell_m', 0.32))
    kappa = float(settings.get('tatos_kappa_max', 0.03))
    delta = float(settings.get('tatos_huber_delta', 0.022))
    if not (0.20 <= cell <= 0.60 and 0.0 < kappa <= 0.20 and 0.0 < delta <= 0.20):
        raise ValueError('invalid TA-TOS grid or robust curvature parameters')
    gx, gy = surface_axes(cell)
    values, weights = _coarse_observations(xyz, cell, gx, gy, settings.get('tatos_min_cell_points', 2))
    observed = weights > 0
    stats = dict(backend='tatos_curvature', coarse_cell_m=cell, kappa_max=kappa, huber_delta=delta,
                 grid_cells=int(gx.size), observed_cells=int(np.count_nonzero(observed)),
                 solver_ms=0.0, constraints=0, constraint_nonzeros=0, iterations=0)
    if stats['observed_cells'] < 6:
        return None, [], stats
    diff = _difference_operator(observed)
    design = np.column_stack((gx[observed], gy[observed], np.ones(stats['observed_cells'])))
    values[observed], convergence = _solve(values[observed], weights[observed], design, diff, kappa, delta)
    stats.update(convergence, constraints=diff.shape[0], constraint_nonzeros=diff.nnz)
    nearest = distance_transform_edt(~observed, return_distances=False, return_indices=True)
    filled = values[tuple(nearest)]
    fine_res = float(settings.get('surface_resolution', 0.05))
    fine_x, fine_y = surface_axes(fine_res)
    coordinate = np.array([(fine_y - gy[0, 0]) / cell, (fine_x - gx[0, 0]) / cell])
    elevation = map_coordinates(filled, coordinate, order=1, mode='nearest', prefilter=False)
    fraction = map_coordinates(observed.astype(float), coordinate, order=1, mode='nearest', prefilter=False)
    grad_y, grad_x = np.gradient(elevation, fine_res)
    supported = (fraction >= 0.78) & (np.hypot(grad_x, grad_y) <= settings['max_slope'])
    if not supported.any():
        return None, [], stats
    surface = surface_from_fields(fine_x, fine_y, elevation, grad_x, grad_y, supported)
    return surface, describe_planes(surface), stats


def detect_tatos_curvature(xyz, config=None, lattice=None):
    start = time.perf_counter()
    surface, planes, stats = fit_tatos_surface(xyz, config)
    result = detect_with_surface(xyz, surface, planes, config, lattice)
    result['processing_ms'] = 1000 * (time.perf_counter() - start)
    result['ground_segmentation'] = stats
    return result
