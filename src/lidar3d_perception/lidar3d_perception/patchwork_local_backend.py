"""Use tunable upstream labels only to select candidates for the shared surface."""

from functools import lru_cache
import hashlib
from importlib.util import module_from_spec, spec_from_file_location
import json
import os
from pathlib import Path
import sysconfig
import time

import numpy as np

from .local_surface import fit_local_surface
from .surface_detector import detect_with_surface
from .wall_ray_evidence import without_wall_returns


@lru_cache(maxsize=1)
def _load_native():
    search = [Path(os.environ['LIDAR3D_WS'])] if 'LIDAR3D_WS' in os.environ else Path(__file__).resolve().parents
    for workspace in search:
        build = workspace / 'build/patchwork_tunable'
        manifest_path = build / 'BUILD_MANIFEST.json'
        if manifest_path.is_file():
            break
    else:
        raise FileNotFoundError('run scripts/build_patchwork_tunable.py before using patchworkpp_local')
    manifest = json.loads(manifest_path.read_text())
    name = 'lidar3d_patchwork_tunable'
    binary = build / (name + sysconfig.get_config_var('EXT_SUFFIX'))
    digest = hashlib.sha256(binary.read_bytes()).hexdigest()
    if digest != manifest['binary_sha256']:
        raise ValueError('tunable Patchwork++ binary sha256 does not match its manifest')
    spec = spec_from_file_location(name, binary)
    native = module_from_spec(spec)
    spec.loader.exec_module(native)
    if manifest['upstream']['commit'] != native.upstream_commit:
        raise ValueError('tunable Patchwork++ upstream revision does not match its manifest')
    return native, digest


def detect_patchwork_local(xyz, config=None, lattice=None):
    start = time.perf_counter()
    settings = config or {}
    origin = np.asarray(lattice['origin'] if lattice is not None else settings.get('pw_origin', (0.12, 0.0, 0.60)))
    if origin.shape != (3,) or not np.isfinite(origin).all():
        raise ValueError('Patchwork++ requires a finite sensor origin')
    points = np.asarray(xyz, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('XYZ must be an Nx3 array')
    points, lattice = without_wall_returns(points, lattice)
    native, digest = _load_native()
    parameters = dict(sensor_height=float(settings.get('pw_sensor_height', origin[2])),
                      th_dist=float(settings.get('pw_th_dist', 0.125)),
                      th_seeds=float(settings.get('pw_th_seeds', 0.125)),
                      uprightness_thr=float(settings.get('pw_uprightness_thr', 0.707)),
                      min_range=float(settings.get('pw_min_range', 0.10)),
                      max_range=float(settings.get('pw_max_range', 5.50)))
    selected = np.flatnonzero(np.isfinite(points).all(axis=1) & (points[:, 0] >= 0.45)
                              & (points[:, 0] <= 5.0) & (np.abs(points[:, 1]) <= 2.2))
    segment_start = time.perf_counter()
    if len(selected):
        segmented = native.segment(np.asarray(points[selected] - origin, dtype=np.float32), **parameters)
        ground = selected[np.asarray(segmented['ground_indices'], dtype=int)]
        native_us = float(segmented['native_time_us'])
    else:
        ground, native_us = selected, 0.0
    segment_ms = 1000 * (time.perf_counter() - segment_start)
    surface, planes = fit_local_surface(points, settings, ground_candidates=points[ground])
    if surface is not None:
        surface.fast_queries = bool(settings.get('surface_fast_queries', False))
    result = detect_with_surface(points, surface, planes, settings, lattice)
    result['processing_ms'] = 1000 * (time.perf_counter() - start)
    result['ground_segmentation'] = dict(backend='patchworkpp_local', upstream_commit=native.upstream_commit,
                                         binary_sha256=digest, ground_count=len(ground), input_count=len(selected),
                                         origin=origin.tolist(), native_time_us=native_us,
                                         segmentation_ms=segment_ms, enable_RNR=False, **parameters)
    return result
