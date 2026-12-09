#!/usr/bin/python3
"""Score paired static and moving native captures, or freeze on development only."""

import argparse
from collections import defaultdict
import hashlib
import json
import math
import os
from pathlib import Path
import sys


WORKSPACE = Path(__file__).resolve().parents[1]
if not os.environ.get('LIDAR3D_WS'):
    os.execv(str(WORKSPACE / 'scripts/env.sh'), [str(WORKSPACE / 'scripts/env.sh'), '/usr/bin/python3', '-B',
                                                 str(Path(__file__).resolve()), *sys.argv[1:]])

import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
import yaml

from lidar3d_evaluation.observability import categorize
from lidar3d_evaluation.undulating_metrics import persistent_fp_rate, rate, score_trial_frame
from lidar3d_perception.cloud import cloud_lattice, cloud_xyz
from lidar3d_perception.surface_detector import surface_backend
from lidar3d_perception.temporal import TemporalBuffer
from lidar3d_perception.terrain_evidence import cell_ids
from lidar3d_sim.undulating_road import road_elevation


BACKENDS = ('baseline_planar', 'local_surface', 'patchworkpp_local', 'tatos_curvature')
VARIANTS = dict(
    baseline_planar=[{}],
    local_surface=[{}, {'surface_fit_sigma': 0.13}, {'surface_fit_sigma': 0.19}],
    patchworkpp_local=[{}, {'pw_th_dist': 0.04, 'pw_th_seeds': 0.05, 'pw_uprightness_thr': 0.85},
                       {'pw_th_dist': 0.065, 'pw_th_seeds': 0.08, 'pw_uprightness_thr': 0.80}],
    tatos_curvature=[{}, {'tatos_cell_m': 0.30, 'tatos_kappa_max': 0.018},
                     {'tatos_cell_m': 0.35, 'tatos_kappa_max': 0.043}])


def save(path, data):
    with path.open('x') as output:
        json.dump(data, output, indent=2, allow_nan=False)


def check_supplement_holdout(manifest, frozen, digest):
    seeds = [case['seed'] for case in manifest['cases']]
    if (manifest['cohort'] != 'supplement_eval' or manifest.get('supplement_freeze_sha256') != digest
            or manifest['config_sha256'] != frozen['reference_sha256'] or not seeds
            or len(seeds) != len(set(seeds)) or set(seeds).intersection(frozen['seeds'])):
        raise ValueError('holdout must bind the precapture freeze and use independent seeds and reference settings')


def _elevation(trial, xy):
    xx, yy = np.asarray(xy).T
    if 'walls' in trial:
        return road_elevation(xx, yy)
    if trial['terrain_kind'] == 'flat':
        return np.zeros_like(xx)
    yaw = math.radians(trial['yaw_offset_deg'])
    cosine, sine = math.cos(yaw), math.sin(yaw)
    if trial['terrain_kind'] == 'cross_slope':
        return math.tan(math.radians(2.5)) * (xx * sine + yy * cosine)
    return road_elevation(trial['anchor_x'] + xx*cosine - yy*sine, xx*sine + yy*cosine)


def _pit_observability(world, origin, trial, target, beam_width):
    center = np.asarray(target['center'][:2])
    half = np.asarray(target['size'][:2]) / 2
    offset = (world[:, :2] - center) / half
    residual = world[:, 2] - _elevation(trial, world[:, :2])
    rect = target['shape'] == 'rectangle'
    radial = np.linalg.norm(offset, axis=1)
    inside = (np.abs(offset) <= 1).all(axis=1) if rect else radial <= 1
    bottom = inside & (residual < -target['depth'] + .017) & (residual > -target['depth'] - .025)
    if not rect:
        bottom &= radial <= 0.70
    wall = inside & (residual < -.012) & ~bottom
    coord = np.linspace(-0.97, 0.97, 32)
    anchors = np.stack(np.meshgrid(coord, coord), axis=-1).reshape(-1, 2)
    if not rect:
        anchors = anchors[np.linalg.norm(anchors, axis=1) <= 0.5]
    xy = center + anchors * half
    samples = np.column_stack((xy, _elevation(trial, xy) - target['depth']))
    steps = np.linspace(0.02, .99, 128)
    sight = origin + steps[None, :, None] * (samples[:, None, :] - origin)
    unit_offset = (sight[..., :2] - center) / half
    terrain_height = _elevation(trial, sight[..., :2].reshape(-1, 2)).reshape(sight.shape[:2])
    if rect:
        depression = target['depth'] * (np.abs(unit_offset) <= 1).all(axis=-1)
    else:
        transition = np.clip((np.linalg.norm(unit_offset, axis=-1) - 0.5) / 0.5, 0.0, 1.0)
        depression = target['depth'] * (1 - transition**2 * (3 - 2*transition))
    visibility = float(np.mean(np.all(sight[..., 2] > terrain_height - depression - 0.002, axis=1)))
    beams = int(len(np.unique(np.flatnonzero(wall) % beam_width)))
    return dict(category=categorize(visibility, int(bottom.sum()), int(wall.sum()), beams),
                bottom_visible_fraction=visibility, bottom_returns=int(bottom.sum()), wall_returns=int(wall.sum()),
                wall_horizontal_beams=beams)


def _base_truth(trial, translation, rotation):
    truth = []
    for item in trial['truth']:
        target = dict(item)
        target['center'] = rotation.inv().apply(np.array(item['center']) - translation).tolist()
        xy = np.asarray(item['footprint'])
        corners = np.column_stack((xy, _elevation(trial, xy)))
        footprint = rotation.inv().apply(corners - translation)
        target['size'] = [*np.ptp(footprint[:, :2], axis=0).tolist(), item['size'][2]]
        truth.append(target)
    return truth


def _no_evidence_free(grid, xyz, world, trial):
    if grid is None:
        return 0
    plane = _elevation(trial, world[:, :2])
    consistent = np.isfinite(world).all(axis=1) & (np.abs(world[:, 2] - plane) < .020)
    cells = cell_ids(xyz[consistent, :2], grid)
    counts = np.bincount(cells[cells >= 0], minlength=len(grid['data']))
    return int(np.count_nonzero((np.asarray(grid['data']) == 0) & (counts < 2)))


def _load_case(directory, mount, dynamic):
    trial = json.loads((directory / 'truth.json').read_text())
    frames = []
    with np.load(directory / 'native_points.npz', allow_pickle=False) as recording:
        rotations = Rotation.from_quat(recording['world_quaternion'])
        for index, raw in enumerate(recording['serialized']):
            message = deserialize_message(raw.tobytes(), PointCloud2)
            xyz = cloud_xyz(message).astype(float) + mount
            lattice = cloud_lattice(message) | {'origin': mount, 'xyz': xyz}
            position, rot = recording['world_translation'][index], rotations[index]
            world = rot.apply(xyz) + position
            truth = _base_truth(trial, position, rot)
            obs = None
            if trial['truth'] and trial['truth'][0]['classification'] == 2 and (index == 2 or dynamic):
                obs = _pit_observability(world, rot.apply(mount) + position, trial, trial['truth'][0], message.width)
            frames.append(dict(xyz=xyz, lattice=lattice, stamp=int(recording['stamp_ns'][index]),
                               sequence=int(recording['sequence'][index]), world=world, truth=truth, obs=obs,
                               pose=(position, rot.as_quat())))
    return trial, frames


def _outputs(trial, frames, settings, detector):
    history = TemporalBuffer()
    summary = []
    for frame in frames:
        xyz, lattice = frame['xyz'], frame['lattice']
        fusion = history.push(frame['stamp'], xyz, frame['pose'], frame['sequence'])
        results = {}
        for mode, source in (('single', xyz), ('three', fusion['xyz'])):
            result = detector(source, settings, lattice=lattice)
            grid = result.get('risk_grid')
            score = score_trial_frame(result['detections'], frame['truth'], grid, (frame['obs'] or {}).get('category'))
            results[mode] = dict(**score, processing_ms=result['processing_ms'], detections=result['detections'],
                                 free_without_ground=_no_evidence_free(grid, xyz, frame['world'], trial),
                                 reliable=result['reference_reliable'])
        summary.append(dict(stamp_ns=frame['stamp'], sequence=frame['sequence'], observability=frame['obs'],
                            truth=frame['truth'], pose_compensated=fusion['pose_compensated'],
                            frames_used=fusion['frames_used'], **results))
    return summary


def _controls(frames, mode):
    return persistent_fp_rate([item[mode]['detections'] for item in frames],
                              sequences=[item['sequence'] for item in frames])


def _judge_dev(scores):
    hazards = [frames for frames in scores if frames[2]['truth']]
    passable = [frames for frames in scores if not frames[2]['truth']]
    misses = sum(not frames[2]['three']['warned'] for frames in hazards)
    persistent = [_controls(frames, 'three') for frames in passable]
    single = [_controls(frames, 'single') for frames in passable]
    false_depth = sum(frames[2]['three']['false_depth_claims'] for frames in hazards)
    return [misses, sum(item['has_persistent_fp'] for item in persistent), false_depth,
            sum(item['single_frame_fp_frames'] for item in single),
            float(np.median([item[2]['three']['processing_ms'] for item in scores]))]


def tune_development(root, output):
    manifest = json.loads((root / 'manifest.json').read_text())
    if manifest['cohort'] != 'dev' or not json.loads((root / 'collection.json').read_text())['complete']:
        raise ValueError('only complete development data may tune parameters')
    defaults = yaml.safe_load(manifest['effective_config'])
    if hashlib.sha256(output.read_bytes()).hexdigest() != manifest['config_sha256']:
        raise ValueError('live configuration changed after capture started')
    defaults.pop('backends', None)
    defaults.pop('_freeze', None)
    scores = {name: [[] for _ in choices] for name, choices in VARIANTS.items()}
    for case in manifest['cases']:
        directory = root / case['id']
        trial, frames = _load_case(directory, manifest['mount'], False)
        for name, choices in VARIANTS.items():
            for index, settings in enumerate(choices):
                outcomes = _outputs(trial, frames, defaults | settings, surface_backend(name))
                scores[name][index].append(outcomes)
                save(directory / f'dev_{name}_{index}.json', outcomes)
    audit, selected = {}, {}
    for name, variants in scores.items():
        scores_by_variant = [_judge_dev(samples) for samples in variants]
        winner = min(range(len(variants)), key=lambda index: scores_by_variant[index])
        selected[name] = VARIANTS[name][winner]
        audit[name] = [dict(selected=index == winner, parameters=parameters, score=score)
                       for index, (parameters, score) in enumerate(zip(VARIANTS[name], scores_by_variant))]
    save(root / 'development_tuning.json', dict(metrics=['misses', 'three_frame_persistent_false_alarms', 'false_depth',
         'false_alarm_frames', 'median_processing_ms'], backends=audit))
    frozen = yaml.safe_dump(defaults | {'backends': selected,
                           '_freeze': {'development_run': manifest['id'], 'seed_first': manifest['cases'][0]['seed'],
                                       'seed_last': manifest['cases'][-1]['seed']}}, sort_keys=False)
    (root / 'frozen_config.yaml').write_text(frozen)
    staged = root / 'promote_frozen.yaml'
    staged.write_text(frozen)
    staged.replace(output)


def _compact_hazards(cases):
    grouped = defaultdict(list)
    for row in cases:
        frames = row['frames']
        frame = frames[2]
        category = (frame['observability'] or {}).get('category', 'stone')
        label = '碎石' if category == 'stone' else '坑洼'
        for key in ('all', row['terrain_kind'], label, row['terrain_kind'] + '/' + label,
                    category, f'{label}/{row["distance"]:.1f}m'):
            grouped[key].append(row)
    summaries = {}
    for group, rows in grouped.items():
        outcomes = [item['frames'][2] for item in rows]
        entries = {}
        for mode in ('single', 'three'):
            data = [item[mode] for item in outcomes]
            count = len(data)
            depth_claims = sum(item['depth_claims'] for item in data)
            entries[mode] = dict(warning_recall=rate(sum(bool(item['warned']) for item in data), count),
                                 confirmed_recall=rate(sum(bool(item['confirmed']) for item in data), count),
                                 false_depth=rate(sum(item['false_depth_claims'] for item in data), depth_claims),
                                 free_over_truth=sum(item['free_over_truth'] for item in data),
                                 free_without_ground=sum(item['free_without_ground'] for item in data),
                                 misses=[row['id'] for row, item in zip(rows, data) if not item['warned']])
        summaries[group] = entries
    return summaries


def _compact_passable(cases):
    grouped = defaultdict(list)
    for row in cases:
        for key in ('all', row['terrain_kind']):
            grouped[key].append(row)
    compact = {}
    for name, rows in grouped.items():
        modes = {}
        for mode in ('single', 'three'):
            data = [_controls(item['frames'], mode) for item in rows]
            modes[mode] = dict(fp_frames=rate(sum(item['single_frame_fp_frames'] for item in data),
                                             sum(item['total_frames'] for item in data)),
                               persistent=rate(sum(item['has_persistent_fp'] for item in data), len(data)))
        compact[name] = modes
    return compact


def _compact_dynamic(rows):
    out = []
    for row in rows:
        frames = row['frames']
        entry = dict(id=row['id'], terrain_kind=row['terrain_kind'], samples=len(frames),
                     full_3d_fusion_frames=sum(item['pose_compensated'] and item['frames_used'] == 3 for item in frames))
        for mode in ('single', 'three'):
            first = next((item['truth'][0]['center'][0] - item['truth'][0]['size'][0]/2 for item in frames
                         if item['truth'] and item[mode]['warned'] and item['truth'][0]['center'][0] >= 0.60), None)
            fp = [[True] if item[mode]['unmatched_warnings'] else [] for item in frames]
            entry[mode] = dict(first_warning_near_edge_m=first, false_alarms=persistent_fp_rate(fp,
                               sequences=[item['sequence'] for item in frames]))
        out.append(entry)
    return out


def evaluate(roots, names):
    manifest_data = [json.loads((root / 'manifest.json').read_text()) for root in roots]
    data = {manifest['cohort']: (root, manifest) for root, manifest in zip(roots, manifest_data)}
    if len(roots) != 3 or set(data) != {'eval_hazards', 'eval_passable', 'eval_dynamic'}:
        raise ValueError('supply exactly three independent evaluation cohorts')
    configs = {item['effective_config'] for item in manifest_data}
    if len(configs) != 1:
        raise ValueError('cohorts were not recorded with one frozen configuration')
    all_seeds = [case['seed'] for item in manifest_data for case in item['cases']]
    if len(set(all_seeds)) != len(all_seeds):
        raise ValueError('cohort seeds overlap')
    live_config = yaml.safe_load(configs.pop())
    freeze = live_config.pop('_freeze')
    if any(freeze['seed_first'] <= seed <= freeze['seed_last'] for seed in all_seeds):
        raise ValueError('evaluation must not reuse development seeds')
    profiles = live_config.pop('backends')
    grouped = {name: {} for name in names}
    for kind, (root, manifest) in data.items():
        collection = json.loads((root / 'collection.json').read_text())
        if not collection['complete']:
            raise ValueError(f'incomplete native cohort: {root}')
        for name in names:
            grouped[name][kind] = []
        for case in manifest['cases']:
            directory = root / case['id']
            trial, frames = _load_case(directory, manifest['mount'], case['dynamic'])
            for name in names:
                output = _outputs(trial, frames, live_config | profiles[name], surface_backend(name))
                save(directory / f'offline_{name}.json', output)
                grouped[name][kind].append(case | {'frames': output})
    overview = {name: dict(core=_compact_hazards(results['eval_hazards']),
                           passable=_compact_passable(results['eval_passable']), dynamic=_compact_dynamic(results['eval_dynamic']),
                           config=profiles[name]) for name, results in grouped.items()}
    destination = data['eval_dynamic'][0] / 'paired_metrics.json'
    save(destination, dict(development=freeze, cohorts=[str(root) for root in roots], backends=overview))
    print(destination, flush=True)
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('roots', type=Path, nargs='+')
    parser.add_argument('--backends', default=','.join(BACKENDS))
    args = parser.parse_args()
    names = args.backends.split(',')
    if len(names) != len(set(names)) or any(name not in BACKENDS for name in names):
        parser.error('invalid or repeated backend')
    roots = [root.resolve() for root in args.roots]
    if any(root.parent != WORKSPACE / 'results/undulating_perception' for root in roots):
        parser.error('all capture directories must be under results/undulating_perception')
    evaluate(roots, names)


if __name__ == '__main__':
    main()
