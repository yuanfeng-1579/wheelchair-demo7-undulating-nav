import math

import numpy as np

from lidar3d_nav_adapter.terrain_cache import TerrainCache


def test_sloped_hazard_is_transformed_in_3d_before_costmap_projection():
    from lidar3d_nav_adapter.terrain_cache import build_local_mark_points

    pitch = math.radians(-7.5)
    pose = ((18.0, 0.0, 0.58), (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2)))
    center, size = (2.0, 0.0, 0.25), (0.02, 0.02)
    elevated = build_local_mark_points(center, size, 0.0, use_detection_z=True)
    flat = build_local_mark_points(center, size, 0.0)
    assert elevated and flat
    assert all(point[2] == 0.25 for point in elevated)
    assert all(point[2] == 0.10 for point in flat)
    cache = TerrainCache(60.0, resolution=0.002)
    cache.remember(elevated, *pose, 1_000_000_000)
    marks = np.asarray(cache.points(1_100_000_000))
    expected = 18.0 + 2.0 * math.cos(pitch) + 0.25 * math.sin(pitch)
    assert abs(marks[:, 0].mean() - expected) <= 0.002
    np.testing.assert_array_equal(marks[:, 2], 0.1)


def test_nonfinite_height_is_not_marked_in_3d_mode():
    from lidar3d_nav_adapter.terrain_cache import build_local_mark_points

    center, size = (2.0, 0.0, float('nan')), (0.02, 0.02)
    assert not build_local_mark_points(center, size, 0.0, use_detection_z=True)
    assert build_local_mark_points(center, size, 0.0)


def test_navigation_can_keep_low_or_unmeasured_stones_out_of_persistent_marking():
    from lidar3d_nav_adapter.terrain_cache import stone_mark_has_height_evidence

    assert not stone_mark_has_height_evidence(.032, True, .04)
    assert not stone_mark_has_height_evidence(.05, False, .04)
    assert stone_mark_has_height_evidence(.04, True, .04)
    assert stone_mark_has_height_evidence(.05, True, .04)
    assert stone_mark_has_height_evidence(0., False, 0.)


def test_aligned_wall_policy_removes_thin_wall_returns_without_discarding_adjacent_hazards():
    from lidar3d_nav_adapter.terrain_cache import MappedStructures

    grid = np.zeros((80, 100))
    grid[60:63, :] = 100
    structures = MappedStructures(grid, .05, (0., -1.), 0.)

    def outline(y_min, y_max, length=.25):
        return [(2., (y_min + y_max)/2), (2.-length/2, y_min), (2.-length/2, y_max),
                (2.+length/2, y_min), (2.+length/2, y_max)]

    assert structures.aligned_risk_policy(outline(1.944, 2.015)) == 'duplicate'
    assert structures.aligned_risk_policy(outline(1.90, 2.00, .10)) == 'unpadded'
    assert structures.aligned_risk_policy(outline(1.70, 2.00, .30)) == 'unpadded'
    assert structures.aligned_risk_policy(outline(1.70, 1.90, .10)) == 'keep'


def test_visible_free_mask_clips_on_wall_and_behind_wall_points_while_keeping_aisle_hazards():
    from lidar3d_nav_adapter.terrain_cache import MappedStructures

    # Wall occupies y in [2.00, 2.15] (rows 60..62 with origin y=-1.0, res=0.05)
    grid = np.zeros((80, 100), dtype=np.int8)
    grid[60:63, :] = 100
    structures = MappedStructures(grid, .05, (0., -1.), 0.)
    sensor_xy = (1.5, 0.0)
    points_xy = np.array([
        [2.0, 1.85],   # real in-aisle hazard right beside wall -> KEEP
        [2.0, 1.98],   # real in-aisle point 2cm in front of wall -> KEEP
        [2.0, 2.02],   # inside occupied wall cell -> CLIP
        [2.0, 2.46],   # ghost point behind/outside wall -> CLIP
        [2.0, 3.50],   # out of map bounds behind wall -> CLIP
    ])
    keep = structures.visible_free_mask(points_xy, sensor_xy)
    np.testing.assert_array_equal(keep, [True, True, False, False, False])
