"""Locally fitted road heights, grown from supported near-field cells."""

import time

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .geometry import cell_medians, default_config, xy_groups
from .surface_model import LocalSurfaceModel
from .wall_ray_evidence import without_wall_returns


def surface_axes(resolution):
    return np.meshgrid(0.45 + resolution * np.arange(int(np.ceil(4.55 / resolution - 1e-9)) + 1),
                       -2.2 + resolution * np.arange(int(np.ceil(4.4 / resolution - 1e-9)) + 1))


def surface_from_fields(gx, gy, elevation, grad_x, grad_y, supported):
    resolution = gx[0, 1] - gx[0, 0]
    slope = np.hypot(grad_x, grad_y)
    normal = np.stack((-grad_x, -grad_y, np.ones_like(elevation)), axis=-1)
    normal /= np.sqrt(1 + slope ** 2)[..., None]
    curvature = np.hypot(np.gradient(grad_x, resolution, axis=1), np.gradient(grad_y, resolution, axis=0))
    return LocalSurfaceModel(float(gx[0, 0]), float(gy[0, 0]), float(resolution),
                             elevation, normal, slope, curvature, supported)


def ground_representatives(xyz, resolution):
    pts = np.asarray(xyz, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError('ground points must be Nx3')
    pts = pts[np.isfinite(pts).all(axis=1)]
    pts = pts[(pts[:, 0] >= 0.45) & (pts[:, 0] <= 5.0) & (np.abs(pts[:, 1]) <= 2.2)]
    cells = np.rint((pts[:, :2] - (0.45, -2.2)) / resolution).astype(np.int32)
    coords, inv, count = xy_groups(cells)
    return coords, cell_medians(pts, inv, count, minimum=1), count


def _local_planes(values, usable, resolution, sigma):
    x, y, z = np.moveaxis(np.where(usable[..., None], values, 0.0), -1, 0)
    fields = np.stack((usable, x, y, z, x*x, x*y, y*y, x*z, y*z))
    mass, *moments = gaussian_filter(fields, (0, sigma/resolution, sigma/resolution), mode='constant', truncate=2.6)
    mx, my, mz, xx, xy, yy, xz, yz = np.array(moments) / np.maximum(mass, 1e-10)
    xx, xy, yy = xx - mx*mx, xy - mx*my, yy - my*my
    xz, yz = xz - mx*mz, yz - my*mz
    ridge = 0.00005
    determinant = (xx + ridge) * (yy + ridge) - xy*xy
    grad_x = ((yy + ridge)*xz - xy*yz) / np.maximum(determinant, 1e-12)
    grad_y = ((xx + ridge)*yz - xy*xz) / np.maximum(determinant, 1e-12)
    intercept = mz - grad_x*mx - grad_y*my
    return grad_x, grad_y, intercept, mass, determinant


def _grow_grid(gx, gy, elevation, grad_x, grad_y, supported, inliers, resolution):
    ids = np.arange(gx.size).reshape(gx.shape)
    edges = []
    for axis in (0, 1):
        near = (slice(None, -1), slice(None)) if axis == 0 else (slice(None), slice(None, -1))
        far = (slice(1, None), slice(None)) if axis == 0 else (slice(None), slice(1, None))
        grad = grad_y if axis == 0 else grad_x
        predicted = resolution * (grad[near] + grad[far]) / 2
        continuous = (np.abs(elevation[far] - elevation[near] - predicted) < 0.023)
        continuous &= np.hypot(grad_x[far] - grad_x[near], grad_y[far] - grad_y[near]) < 0.23
        mask = supported[near] & supported[far] & continuous
        edges.append((ids[near][mask], ids[far][mask]))
    start, end = map(np.concatenate, zip(*edges))
    graph = coo_matrix((np.ones(len(start), dtype=bool), (start, end)), shape=(gx.size, gx.size)).tocsr()
    _, components = connected_components(graph, directed=False)
    seeds = supported & inliers & (gx <= 1.65) & (np.abs(gy) <= 0.8)
    if not seeds.any():
        return np.zeros_like(supported)
    component_ids = components.reshape(supported.shape)
    counts = np.bincount(component_ids[seeds])
    near_regions = np.flatnonzero(counts >= 3)
    return supported & np.isin(component_ids, near_regions)


def describe_planes(surface, stride=0.30):
    step = max(1, round(stride / surface.resolution))
    planes = []
    for row, col in np.argwhere(surface.supported[::step, ::step]) * step:
        x_coord = surface.origin_x + col * surface.resolution
        y_coord = surface.origin_y + row * surface.resolution
        z_coord = surface.elevation[row, col]
        normal = surface.normals[row, col]
        slope_x, slope_y = -normal[:2] / normal[2]
        planes.append(dict(a=float(slope_x), b=float(slope_y), c=float(z_coord - slope_x*x_coord - slope_y*y_coord),
                           center=[float(x_coord), float(y_coord), float(z_coord)], normal=normal.tolist(),
                           extent=[stride, stride, 0.0], fitted_points=0, rmse=0.0, reliability=1.0,
                           valid=True, global_plane=False))
    return planes


def fit_local_surface(xyz, config=None, ground_candidates=None):
    settings = default_config() | (config or {})
    resolution = float(settings.get('surface_resolution', 0.05))
    gx, gy = surface_axes(resolution)
    coords, reps, _ = ground_representatives(xyz if ground_candidates is None else ground_candidates, resolution)
    if len(reps) < settings['min_ground_cells']:
        return None, []
    col, row = coords.T
    values = np.zeros((*gx.shape, 3))
    values[row, col] = reps
    seen = np.zeros(gx.shape, dtype=bool)
    seen[row, col] = True
    sigma = float(settings.get('surface_fit_sigma', 0.16))
    grad_x, grad_y, intercept, _, _ = _local_planes(values, seen, resolution, sigma)
    initial = grad_x * values[..., 0] + grad_y * values[..., 1] + intercept
    inliers = seen & (np.abs(values[..., 2] - initial) <= settings.get('surface_inlier_band', 0.024))
    if np.count_nonzero(inliers) < settings['min_ground_cells']:
        return None, []
    grad_x, grad_y, intercept, mass, determinant = _local_planes(values, inliers, resolution, sigma)
    elevation = grad_x * gx + grad_y * gy + intercept
    nearby = distance_transform_edt(~inliers, sampling=resolution) <= settings.get('surface_support_radius', 0.23)
    eligible = (nearby & (mass >= 0.025) & (determinant >= 2e-7)
                & (np.hypot(grad_x, grad_y) <= settings['max_slope']))
    supported = _grow_grid(gx, gy, elevation, grad_x, grad_y, eligible, inliers, resolution)
    if np.count_nonzero(supported & inliers) < settings['min_ground_cells']:
        return None, []
    surface = surface_from_fields(gx, gy, elevation, grad_x, grad_y, supported)
    planes = [] if settings.get('surface_early_only') else describe_planes(surface)
    return surface, planes


def detect_local_surface(xyz, config=None, lattice=None):
    from .surface_detector import detect_with_surface

    start = time.perf_counter()
    xyz, lattice = without_wall_returns(xyz, lattice)
    surface, planes = fit_local_surface(xyz, config)
    if surface is not None:
        surface.fast_queries = bool((config or {}).get('surface_fast_queries', False))
    result = detect_with_surface(xyz, surface, planes, config, lattice)
    result['processing_ms'] = 1000 * (time.perf_counter() - start)
    return result


def current_frame_warning_local(points, lattice, config=None):
    settings = (config or {}) | {'enable_negative': True, 'surface_early_only': True}
    result = detect_local_surface(points, settings, lattice)
    for item in result['detections']:
        if item['height_valid']:
            item.update(height_valid=False, observed_height=0.0)
    return result['reference_reliable'], result['detections']
