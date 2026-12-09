import sys
from pathlib import Path

import numpy as np


SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
try:
    from verify_undulating_nav import clearance, wall_echo_mask, wall_audit
finally:
    sys.path.pop(0)


def test_clearance_sign_separates_touches_from_safe_passes():
    footprint = [[-.32, -.24], [.32, -.24], [.32, .24], [-.32, .24]]
    hazard = [[.42, -.15], [.72, -.15], [.72, .15], [.42, .15]]
    identity = [0., 0., 0., 1.]
    assert abs(clearance(footprint, [0., 0., 0.], identity, hazard) - .10) < 1e-8
    assert clearance(footprint, [.18, 0., 0.], identity, hazard) < 0


def test_wall_audit_counts_only_measured_wall_beams_and_detects_removed_ranges():
    endpoints = np.array([[4., 2.0, .3], [4., 1.4, .1], [4., 2.0, 2.0], [np.nan, 2., 0.]])
    walls = [[0., 34., 2., 2.15]]
    marked = wall_echo_mask(endpoints, walls)
    np.testing.assert_array_equal(marked, [True, False, False, False])
    assert wall_audit(marked, [2.4, np.nan, 1.0, np.inf]) == (1, 0)
    assert wall_audit(marked, [np.nan, 1.2, 1.0, np.inf]) == (1, 1)


def test_goal_requires_active_lifecycle_and_localization_not_action_discovery():
    sys.path.insert(0, str(SCRIPTS))
    try:
        from verify_undulating_nav import navigation_ready
    finally:
        sys.path.pop(0)
    incomplete = {'amcl': 3, 'bt_navigator': 2}
    active = incomplete | {'bt_navigator': 3}
    assert not navigation_ready(True, True, True, True, incomplete)
    assert not navigation_ready(True, True, True, False, active)
    assert navigation_ready(True, True, True, True, active)


def test_local_costmap_audit_preserves_lethal_cell_centers_and_unknown_is_not_lethal():
    sys.path.insert(0, str(SCRIPTS))
    try:
        from verify_undulating_nav import lethal_centers
    finally:
        sys.path.pop(0)
    data = [[-1, 99, 100], [100, 0, 0]]
    np.testing.assert_allclose(lethal_centers(data, .10, (1.0, -1.0)), [[1.25, -.95], [1.05, -.85]])
