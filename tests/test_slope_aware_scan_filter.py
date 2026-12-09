import numpy as np

from lidar3d_nav_adapter.terrain_cache import MappedStructures


IDENTITY = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
FOOTPRINT = ((0.32, 0.24), (0.32, -0.24), (-0.32, -0.24), (-0.32, 0.24))


def test_fresh_ramp_echo_removed_but_high_wall_and_stale_echo_preserved():
    from lidar3d_nav_adapter.slope_scan_filter import SlopeScanFilter

    filter_core = SlopeScanFilter(FOOTPRINT)
    xs, ys = np.meshgrid(np.arange(.45, 5.05, .10), np.arange(-2.2, 2.25, .10))
    surface = np.where(abs(ys) < 1.5, xs * (.35 / 2.66), .05)
    filter_core.update_road_surface_arrays(.45, -2.2, .10, surface, np.full_like(surface, .13),
                                           np.ones(surface.shape, bool), np.zeros(surface.shape, bool),
                                           IDENTITY, 1_000_000_000)
    points = [(2.66, 0.0, .35), (2.0, 1.9, .35)]
    mask, stats = filter_core.filter_points_in_base3d(points, IDENTITY, 1_050_000_000)
    assert list(mask) == [True, False]
    assert stats['front_removed'] == 1
    mask, _ = filter_core.filter_points_in_base3d(points, IDENTITY, 1_400_000_000)
    assert list(mask) == [False, False]


def test_hazard_support_and_map_wall_are_never_cleared_as_road():
    from lidar3d_nav_adapter.slope_scan_filter import SlopeScanFilter

    filter_core = SlopeScanFilter(FOOTPRINT)
    surface = np.zeros((9, 25))
    supported = np.ones(surface.shape, bool)
    hazard = np.zeros(surface.shape, bool)
    hazard[4, 6] = True
    supported[4, 17] = False
    static_map = np.zeros((30, 40))
    static_map[10, 13] = 100
    filter_core.update_static_map(MappedStructures(static_map, .10, (0.0, -1.0), 0.0))
    filter_core.update_road_surface_arrays(.45, -.40, .10, surface, surface, supported, hazard,
                                           IDENTITY, 1_000_000_000)
    points = [(1.08, 0.0, 0.0), (1.35, 0.0, 0.0), (2.18, 0.0, 0.0), (2.50, 0.0, 0.0), (0., 0., .35)]
    mask, stats = filter_core.filter_points_in_base3d(points, IDENTITY, 1_050_000_000)
    assert list(mask) == [False, False, False, True, True]
    assert stats['wall_protected'] == 1


def test_rear_uses_fresh_odom_height_and_respects_map_wall():
    from lidar3d_nav_adapter.slope_scan_filter import SlopeScanFilter

    filter_core = SlopeScanFilter(FOOTPRINT)
    filter_core.remember_traversed_cells([(15.5, 0.0, 0.0)], 1_000_000_000)
    moved = ((18.5, 0.0, .35), IDENTITY[1])
    points = [(-3., 0.0, -.33), (-3., 0.0, 0.)]
    mask, _ = filter_core.filter_points_in_base3d(points, moved, 2_000_000_000)
    assert list(mask) == [True, False]
    static_map = np.zeros((30, 200))
    static_map[10, 155] = 100
    filter_core.update_static_map(MappedStructures(static_map, .10, (0.0, -1.0), 0.0))
    mask, _ = filter_core.filter_points_in_base3d(points, moved, 3_000_000_000)
    assert list(mask) == [False, False]
    assert not filter_core.is_traversed_road_hit((15.5, 0.0, .02), 16_100_000_000)


def test_surface_is_queried_in_its_measurement_pose_without_using_future_data():
    from lidar3d_nav_adapter.slope_scan_filter import SlopeScanFilter

    filter_core = SlopeScanFilter(FOOTPRINT)
    data = np.zeros((9, 25))
    filter_core.update_road_surface_arrays(.45, -.40, .10, data, data, np.ones(data.shape, bool),
                                           np.zeros(data.shape, bool), IDENTITY, 1_000_000_000)
    moved = ((.4, 0.0, .1), IDENTITY[1])
    point = [(1.0, 0.0, -.1)]
    assert filter_core.filter_points_in_base3d(point, moved, 1_050_000_000)[0][0]
    assert not filter_core.filter_points_in_base3d(point, moved, 950_000_000)[0][0]


def test_aligned_simulation_keeps_wall_when_amcl_shifts_the_endpoint():
    from lidar3d_nav_adapter.slope_scan_filter import SlopeScanFilter

    filter_core = SlopeScanFilter(FOOTPRINT)
    static_map = np.zeros((50, 200))
    static_map[5, 135] = 100
    filter_core.update_static_map(MappedStructures(static_map, .10, (0.0, -2.5), 0.0))
    filter_core.remember_traversed_cells([(13.55, -1.95, -.08)], 1_000_000_000)
    robot = ((17.55, 0.0, .3), IDENTITY[1])
    point = [(-4., -1.95, -.38)]
    drifted = ((0.0, .40, 0.0), IDENTITY[1])
    assert filter_core.filter_points_in_base3d(point, robot, 2_000_000_000, map_from_odom=drifted)[0][0]
    mask, stats = filter_core.filter_points_in_base3d(point, robot, 2_000_000_000, map_from_odom=drifted,
                                                      also_guard_aligned_odom=True)
    assert not mask[0]
    assert stats['wall_protected'] == 1
