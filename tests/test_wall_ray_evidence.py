import numpy as np


def _wall():
    from lidar3d_perception.wall_ray_evidence import MappedWallRays

    cells = np.zeros((25, 90), dtype=np.int8)
    cells[14:17, 5:85] = 100
    cells[4:6, :] = -1
    return MappedWallRays(cells, .05, (0., -.5), 0.)


def test_only_an_occupied_intersection_strictly_before_ground_occludes_it():
    wall = _wall()
    sensor = [0., 0., .60]
    targets = [[2., .24, 0.], [2., .19, 0.], [2., .202, 0.], [2., -.4, 0.],
               [2., float('nan'), 0.]]
    np.testing.assert_array_equal(wall.blocks(sensor, targets), [True, False, False, False, False])
    np.testing.assert_array_equal(wall.hits(targets), [True, False, True, False, False])
    assert not np.any(wall.blocks([1., .25, .6], targets))


def test_ray_leaving_the_map_is_blocked_only_if_it_crosses_occupied_interior():
    wall = _wall()
    assert wall.blocks([1., 0., .6], [[1., 1., 0.]])[0]
    assert not wall.blocks([0., .35, .6], [[3., .35, 0.]])[0]


def test_rotated_grid_uses_grid_coordinates_and_keeps_its_top_edge_open():
    from lidar3d_perception.wall_ray_evidence import MappedWallRays

    cells = np.zeros((2, 2), dtype=np.int8)
    cells[0, 1] = 100
    wall = MappedWallRays(cells, .5, (3., 2.), np.pi / 2)
    assert wall.hits([[2.75, 2.75, 0.]])[0]
    assert wall.blocks([2.75, 2., .6], [[2.75, 3.4, 0.]])[0]
    assert not wall.blocks([2.5, 2., .6], [[2.5, 3.4, 0.]])[0]


def test_wall_echo_range_tolerates_noise_on_both_sides_of_the_wall():
    wall = _wall()
    sensor = [1., 0., .60]
    # The first two returns straddle the wall face and agree within sensor noise.
    # A road object ahead of the face and a point behind the wall do not agree.
    targets = [[1., .19, .4], [1., .21, .4], [1., .15, .05], [1., .29, .4]]
    np.testing.assert_array_equal(wall.echoes(sensor, targets), [True, True, False, False])


def test_wall_echo_recognizes_grazing_angle_face_returns_without_suppressing_near_wall_stones():
    wall = _wall()
    sensor = [0., -1., .60]
    # [3.8, 0.18, 0.30] is only 2 cm off the y=0.20 wall face, viewed at a 17 deg grazing angle
    # where along-ray distance exceeds 3 cm; [3.8, 0.15, 0.05] is a real stone 5 cm from the wall;
    # [3.8, 0.37, 0.30] lies behind the occupied wall and is occluded.
    targets = [[3.8, .18, .30], [3.8, .15, .05], [3.8, .37, .30]]
    np.testing.assert_array_equal(wall.echoes(sensor, targets), [True, False, False])


def test_wall_echoes_do_not_bias_the_single_frame_road_fit(monkeypatch):
    from lidar3d_perception import local_surface

    road_and_stone = [[1., .09, 0.], [1., .11, .05]]
    points = np.array(road_and_stone + [[1., .199, .4], [1., .202, .35], [1., .24, .2]])
    received = []

    def fit(xyz, settings):
        received.append(xyz.tolist())
        return None, []

    monkeypatch.setattr(local_surface, 'fit_local_surface', fit)
    lattice = dict(origin=[1., 0., .60], wall_evidence=(_wall(), ([0., 0., 0.], [0., 0., 0., 1.])))
    local_surface.current_frame_warning_local(points, lattice)
    assert received == [road_and_stone]


def test_wall_evidence_breaks_wall_shaped_missing_rays_but_keeps_the_same_ground_gap():
    from lidar3d_perception.surface_detector import _pit_edges

    xx, yy = np.meshgrid(np.linspace(2.8, 3.1, 5), np.linspace(.07, .31, 17), indexing='ij')
    nominal = np.column_stack((xx.ravel(), yy.ravel(), np.zeros(xx.size)))
    points = nominal.copy()
    holes = (xx.ravel() > 2.83) & (xx.ravel() < 3.07) & (yy.ravel() > .205) & (yy.ravel() < .30)
    points[holes] = np.nan
    directions = nominal - [0., 0., .6]
    directions /= np.linalg.norm(directions, axis=1)[:, None]
    settings = dict(x_min=.6, x_max=5., y_max=.8, surface_localized_pit_edges=True)
    residual = points[:, 2]
    assert _pit_edges(points, nominal, directions, residual, np.isfinite(residual), xx.shape[1], settings)
    blocked = _wall().blocks([0., 0., .6], nominal)
    assert not _pit_edges(points, nominal, directions, residual, np.isfinite(residual), xx.shape[1], settings,
                          wall_blocked=blocked)
    shifted = nominal - [0., .12, 0.]
    shifted_points = points - [0., .12, 0.]
    assert _pit_edges(shifted_points, shifted, directions, residual, np.isfinite(residual), xx.shape[1], settings,
                      wall_blocked=_wall().blocks([0., 0., .6], shifted))


def test_occluded_road_votes_stay_unknown_while_visible_road_can_clear():
    from lidar3d_perception.local_surface import surface_from_fields
    from lidar3d_perception.surface_detector import detect_with_surface
    from lidar3d_perception.terrain_evidence import cell_ids

    xx, yy = np.meshgrid(np.arange(.5, 3., .05), np.arange(-.4, .6, .05))
    zeros = np.zeros_like(xx)
    surface = surface_from_fields(xx, yy, zeros, zeros, zeros, np.ones_like(xx, dtype=bool))
    points = np.array([[1.01, .11, 0.], [1.01, .14, 0.], [1.04, .11, 0.], [1.04, .14, 0.],
                       [1.01, .26, 0.], [1.01, .29, 0.], [1.04, .26, 0.], [1.04, .29, 0.]])
    source = np.array([0., 0., .6])
    directions = points - source
    directions /= np.linalg.norm(directions, axis=1)[:, None]
    lattice = dict(xyz=points, directions=directions, origin=source, shape=(4, 2))
    pose = ([0., 0., 0.], [0., 0., 0., 1.])
    config = dict(enable_negative=True, x_min=.6, x_max=3., y_max=.4)
    reference = detect_with_surface(points, surface, [], config, lattice)['risk_grid']
    candidate = detect_with_surface(points, surface, [], config, lattice | {'wall_evidence': (_wall(), pose)})
    visible, occluded = cell_ids(points[[0, 4], :2], reference)
    assert reference['data'][visible] == reference['data'][occluded] == 0
    assert candidate['risk_grid']['data'][visible] == 0
    assert candidate['risk_grid']['data'][occluded] == -1


def test_ros_map_and_sample_pose_are_optional_for_both_detection_paths(monkeypatch):
    from pathlib import Path

    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import LookupException
    from lidar3d_perception import local_surface

    workspace = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(workspace / 'src/lidar3d_perception/scripts'))
    from perception_node import PendingCloud, PerceptionNode

    config = workspace / 'config/undulating_perception.yaml'
    rclpy.init(args=['--ros-args', '-p', f'config_file:={config}', '-p', 'surface_backend:=patchworkpp_local',
                     '-p', 'early_backend:=local_surface', '-p', 'world_frame:=odom', '-p', 'use_sim_time:=true',
                     '-p', 'wall_ray_evidence:=true', '-p', 'nearfield_enabled:=false'])
    node = None
    try:
        node = PerceptionNode()
        assert any(topic == '/map' for topic, _ in node.get_subscriber_names_and_types_by_node(
            node.get_name(), node.get_namespace()))
        msg = PointCloud2()
        msg.header.stamp.sec = 4
        xyz, lattice = np.empty((0, 3)), {'origin': [0., 0., .6]}
        monkeypatch.setattr(node, 'decode_cloud', lambda message: (xyz, lattice))
        early, main, stamps = [], [], []

        def warning(source, observation, settings):
            early.append(observation)
            return True, []

        def detector(source, settings, lattice):
            main.append(lattice)
            return dict(reference_reliable=True, planes=[], detections=[], processing_ms=0.)

        def sample_pose(stamp):
            stamps.append(stamp.nanoseconds)
            if len(stamps) < 3:
                raise LookupException('no pose at the scan time')
            return ([0., 0., 0.], [0., 0., 0., 1.])

        monkeypatch.setattr(local_surface, 'current_frame_warning_local', warning)
        monkeypatch.setattr(node, 'backend', detector)
        monkeypatch.setattr(node, 'world_pose', sample_pose)

        def process_scan():
            packet = PendingCloud(msg, 0.)
            node.publish_early(packet)
            node.cloud(msg, packet=packet)

        process_scan()
        assert early[-1] is lattice and main[-1] is lattice and not stamps
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 2
        grid.info.resolution = .05
        grid.info.origin.orientation.w = 1.
        grid.data = [0, 100, 0, 100]
        node.update_wall_map(grid)
        process_scan()
        assert early[-1] is lattice and main[-1] is lattice
        process_scan()
        assert early[-1]['wall_evidence'][0] is node.wall_map
        assert main[-1]['wall_evidence'] == early[-1]['wall_evidence']
        assert 'wall_evidence' not in lattice and stamps == [4_000_000_000] * 4
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def test_process_pending_waits_for_world_pose_before_early_warning_when_wall_map_loaded(monkeypatch):
    from pathlib import Path
    import time as pytime

    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2

    workspace = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(workspace / 'src/lidar3d_perception/scripts'))
    from perception_node import PendingCloud, PerceptionNode

    config = workspace / 'config/undulating_perception.yaml'
    rclpy.init(args=['--ros-args', '-p', f'config_file:={config}', '-p', 'surface_backend:=patchworkpp_local',
                     '-p', 'early_backend:=local_surface', '-p', 'world_frame:=odom', '-p', 'use_sim_time:=true',
                     '-p', 'wall_ray_evidence:=true', '-p', 'nearfield_enabled:=false',
                     '-p', 'target_frame:=base_footprint_3d'])
    node = None
    try:
        node = PerceptionNode()
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 2
        grid.info.resolution = .05
        grid.info.origin.orientation.w = 1.
        grid.data = [0, 100, 0, 100]
        node.update_wall_map(grid)
        early_calls = []
        cloud_calls = []
        monkeypatch.setattr(node, 'publish_early', lambda pkt: early_calls.append(pkt))
        monkeypatch.setattr(node, 'cloud', lambda msg, received_monotonic=None, packet=None: cloud_calls.append(packet))
        monkeypatch.setattr(node.buffer, 'can_transform', lambda target, source, stamp: target != 'odom')
        msg = PointCloud2()
        msg.header.frame_id = 'base_footprint_3d'
        msg.header.stamp.sec = 5
        node.pending.append(PendingCloud(msg, pytime.monotonic()))
        node.process_pending()
        # Must wait for odom->base_footprint_3d TF before firing early warning when wall_map is active.
        assert not early_calls
        assert not cloud_calls
        assert len(node.pending) == 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def test_three_frame_mode_strips_wall_returns_per_frame_before_temporal_fusion(monkeypatch):
    from pathlib import Path

    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2

    workspace = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(workspace / 'src/lidar3d_perception/scripts'))
    from perception_node import PerceptionNode

    config = workspace / 'config/undulating_perception.yaml'
    rclpy.init(args=['--ros-args', '-p', f'config_file:={config}', '-p', 'surface_backend:=patchworkpp_local',
                     '-p', 'early_backend:=disabled', '-p', 'fusion_mode:=three', '-p', 'world_frame:=odom',
                     '-p', 'use_sim_time:=true', '-p', 'wall_ray_evidence:=true', '-p', 'nearfield_enabled:=false',
                     '-p', 'target_frame:=base_footprint_3d'])
    node = None
    try:
        node = PerceptionNode()
        cells = np.zeros((25, 90), dtype=np.int8)
        cells[14:17, 5:85] = 100  # wall y in [0.20, 0.35], x in [0.25, 4.25]
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width, grid.info.height = 90, 25
        grid.info.resolution = .05
        grid.info.origin.position.y = -.5
        grid.info.origin.orientation.w = 1.
        grid.data = cells.ravel().tolist()
        node.update_wall_map(grid)
        # Frame 1 at world x=0.0 has a road point and a wall-face return at y=0.195 (within 3cm of wall at 0.20).
        # Frame 2 moves forward to x=0.40 where a naive ray from frame 2 origin to frame 1's wall point has parallax.
        poses = {1: ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
                 2: ([0.4, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])}
        clouds = {
            1: np.array([[1.0, 0.05, 0.0], [1.0, 0.195, 0.30]]),
            2: np.array([[1.0, 0.05, 0.0]]),
        }
        seen_xyz = []
        monkeypatch.setattr(node, 'world_pose', lambda stamp: poses[stamp.nanoseconds // 100_000_000])
        monkeypatch.setattr(node, 'decode_cloud', lambda msg: (
            clouds[msg.header.stamp.nanosec // 100_000_000],
            {'origin': [0.0, 0.0, 0.6], 'xyz': clouds[msg.header.stamp.nanosec // 100_000_000]}))
        monkeypatch.setattr(node, 'backend', lambda xyz, cfg, lattice=None: (
            seen_xyz.append(np.asarray(xyz).copy()) or dict(reference_reliable=True, planes=[], detections=[], processing_ms=0.)))

        for step in (1, 2):
            msg = PointCloud2()
            msg.header.frame_id = 'base_footprint_3d'
            msg.header.stamp.sec = 0
            msg.header.stamp.nanosec = step * 100_000_000
            node.cloud(msg)
        # TemporalBuffer must NOT retain frame 1's wall return (z=0.30) when frame 2 runs!
        assert len(seen_xyz) == 2
        assert np.all(seen_xyz[-1][:, 2] < 0.10)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
