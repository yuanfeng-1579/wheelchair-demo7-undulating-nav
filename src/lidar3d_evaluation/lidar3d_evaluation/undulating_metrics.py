"""Offline-only paired scene and consecutive warning scoring."""

import numpy as np

from .object_metrics import match_objects, wilson


def persistent_fp_rate(frame_detections, consecutive=3, sequences=None):
    if consecutive < 1:
        raise ValueError('consecutive must be positive')
    count = len(frame_detections)
    if sequences is None:
        sequences = range(count)
    if len(sequences) != count:
        raise ValueError('expected one sequence per frame')
    run = longest = events = positive = 0
    previous = None
    for sequence, detections in zip(sequences, frame_detections):
        if previous is not None and sequence != previous + 1:
            run = 0
        previous = sequence
        run = run + 1 if detections else 0
        positive += bool(detections)
        events += run == consecutive
        longest = max(longest, run)
    return dict(single_frame_fp_frames=positive, total_frames=count, persistent_fp_events=events,
                has_persistent_fp=events > 0, longest_fp_run=longest,
                single_frame_fp_rate=positive/count if count else None)


def _masked_free(grid, targets):
    if grid is None:
        return 0
    resolution = grid['resolution']
    y, x = np.nonzero(np.asarray(grid['data']).reshape(grid['height'], grid['width']) == 0)
    centers = (np.column_stack((x, y)) + 0.5) * resolution + grid['origin'][:2]
    overlap = np.zeros(len(centers), dtype=bool)
    for target in targets:
        center = np.asarray(target['center'][:2])
        half = (np.asarray(target['size'][:2]) + resolution) / 2
        overlap |= (np.abs(centers - center) < half - 1e-8).all(axis=1)
    return int(overlap.sum())


def score_trial_frame(detections, truth, grid=None, pit_category=None):
    confirmed = match_objects(detections, truth)
    diagnostic_preds = [dict(item, classification=2) if item['classification'] == 3 else item for item in detections]
    warned = match_objects(diagnostic_preds, truth)
    exact_matches = {pair['prediction']: truth[pair['truth']] for pair in confirmed['matches']}
    false_depth = 0
    boundary_size_disagreements = 0
    for index, item in enumerate(detections):
        target = exact_matches.get(index)
        if item.get('depth_valid', False):
            false_depth += (target is None or pit_category in ('B', 'C')
                            or abs(item['observed_depth'] - target.get('depth', -1.0)) > 0.02)
        if target is not None:
            field = 'height' if target['classification'] == 1 else 'depth'
            valid = item.get(field + '_valid') and field in target
            if valid and not (field == 'depth' and pit_category in ('B', 'C')):
                expected, measured = target[field], item['observed_' + field]
                boundary_size_disagreements += (0.045 <= expected <= 0.055 and 0.045 <= measured <= 0.055
                                                and (expected >= 0.05) != (measured >= 0.05))
    return dict(warned=warned['tp'], confirmed=confirmed['tp'], unmatched_warnings=warned['fp'],
                height_errors=confirmed['height_abs_errors'], depth_errors=confirmed['depth_abs_errors'],
                false_depth_claims=false_depth, depth_claims=sum(item.get('depth_valid', False) for item in detections),
                boundary_size_disagreements=boundary_size_disagreements,
                free_over_truth=_masked_free(grid, truth))


def rate(successes, samples):
    return dict(success=successes, samples=samples, rate=successes/samples if samples else None,
                wilson95=wilson(successes, samples))
