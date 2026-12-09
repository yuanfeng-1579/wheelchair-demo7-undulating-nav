from pathlib import Path
import sys
import time
import unittest

import numpy as np

from lidar3d_evaluation.undulating_metrics import persistent_fp_rate, score_trial_frame


class UndulatingEvalTests(unittest.TestCase):
    def test_development_ranking_catches_fusion_only_persistent_false_alarms(self):
        workspace = Path(__file__).resolve().parents[1]
        sys.path.insert(0, str(workspace / 'scripts'))
        try:
            from evaluate_undulating_perception import _judge_dev
        finally:
            sys.path.pop(0)
        fused_only = [dict(truth=[], sequence=index, single={'detections': []},
                           three={'detections': [{}], 'processing_ms': 100.0}) for index in (1, 2, 3)]
        single_only = [dict(truth=[], sequence=index, single={'detections': [{}]},
                            three={'detections': [], 'processing_ms': 100.0}) for index in (1, 2, 3)]
        self.assertLess(_judge_dev([single_only]), _judge_dev([fused_only]))

    def test_supplement_repeats_scenarios_on_disjoint_development_and_evaluation_seeds(self):
        from collections import Counter

        workspace = Path(__file__).resolve().parents[1]
        sys.path.insert(0, str(workspace / 'scripts'))
        try:
            from run_undulating_perception_suite import SEED_BASE, _cases
        finally:
            sys.path.pop(0)
        self.assertIn('supplement_dev', SEED_BASE)
        self.assertIn('supplement_eval', SEED_BASE)
        dev, evaluation = (_cases(cohort, SEED_BASE[cohort]) for cohort in ('supplement_dev', 'supplement_eval'))
        matrix = lambda cases: Counter((case['terrain_kind'], case['hazard_kind'], case['distance'] if case['dynamic']
                                        or case['hazard_kind'] != 'none' else None, case['dynamic']) for case in cases)
        self.assertEqual(matrix(dev), matrix(evaluation))
        self.assertFalse({case['seed'] for case in dev} & {case['seed'] for case in evaluation})
        for cohort in ('dev', 'eval_hazards', 'eval_passable', 'eval_dynamic'):
            self.assertFalse({case['seed'] for case in dev + evaluation}
                             & {case['seed'] for case in _cases(cohort, SEED_BASE[cohort])})
        self.assertGreaterEqual(matrix(dev)['convex_down', 'pit_bowl', 3.0, False], 2)
        self.assertGreaterEqual(matrix(dev)['convex_down', 'pit_rect', 3.0, False], 2)
        self.assertGreaterEqual(matrix(dev)['concave_up', 'none', None, False], 10)
        self.assertTrue(matrix(dev)['concave_up', 'stone_box', 1.5, False])
        self.assertTrue(matrix(dev)['concave_up', 'pit_rect', 1.5, False])
        self.assertTrue(matrix(dev)['manhole', 'none', 3.35, True])

    def test_supplement_holdout_requires_the_precapture_freeze_and_unseen_seeds(self):
        workspace = Path(__file__).resolve().parents[1]
        sys.path.insert(0, str(workspace / 'scripts'))
        try:
            from evaluate_undulating_perception import check_supplement_holdout
        finally:
            sys.path.pop(0)
        frozen = dict(seeds=[730000], reference_sha256='reference')
        manifest = dict(cohort='supplement_eval', cases=[dict(seed=850000)],
                        config_sha256='reference', supplement_freeze_sha256='frozen')
        check_supplement_holdout(manifest, frozen, 'frozen')
        for invalid in (
            manifest | dict(supplement_freeze_sha256=None),
            manifest | dict(config_sha256='other'),
            manifest | dict(cases=[dict(seed=730000)]),
            manifest | dict(cohort='eval_hazards'),
        ):
            with self.assertRaises(ValueError):
                check_supplement_holdout(invalid, frozen, 'frozen')

    def test_three_frame_persistent_fp_counts_consecutive_only(self):
        frames = [[], [{'c': 1}], [], [{'c': 1}], [{'c': 1}], [{'c': 1}]]
        summary = persistent_fp_rate(frames, consecutive=3)
        self.assertEqual(summary['single_frame_fp_frames'], 4)
        self.assertEqual(summary['persistent_fp_events'], 1)
        self.assertTrue(summary['has_persistent_fp'])

    def test_persistent_episodes_do_not_count_overlapping_windows_or_skip_sequences(self):
        frames = [[{}], [{}], [{}], [{}], [{}], [{}], [{}]]
        summary = persistent_fp_rate(frames, sequences=[1, 2, 4, 5, 6, 7, 8])
        self.assertEqual(summary['persistent_fp_events'], 1)
        self.assertEqual(summary['longest_fp_run'], 5)

    def test_suspected_pit_counts_as_warning_not_measured_and_free_is_audited(self):
        target = dict(classification=2, center=[1.0, 0.0, -0.025], size=[0.30, 0.30, 0.05], depth=0.05)
        prediction = dict(classification=3, center=[1.0, 0.0, 0.0], size=[0.30, 0.30, 0.025], depth_valid=False)
        grid = dict(origin=[0.85, -0.15, 0.0], resolution=0.1, width=3, height=3, data=[0] + [-1] * 8)
        score = score_trial_frame([prediction], [target], grid)
        self.assertEqual(score['warned'], 1)
        self.assertEqual(score['confirmed'], 0)
        self.assertEqual(score['false_depth_claims'], 0)
        self.assertEqual(score['free_over_truth'], 1)

    def test_weak_pit_wall_requires_road_on_both_lateral_shoulders(self):
        from lidar3d_perception.surface_detector import _pit_edges

        xs, ys = np.meshgrid([3.0, 3.1, 3.2], np.linspace(-0.30, 0.30, 41), indexing='ij')
        expected = np.column_stack((xs.ravel(), ys.ravel(), np.zeros(xs.size)))
        directions = np.tile([1.0, 0.0, 0.0], (xs.size, 1))
        settings = dict(x_min=0.6, x_max=5.0, y_max=0.8, surface_localized_pit_edges=True)
        for extent, alerted in ((0.06, True), (0.25, False)):
            with self.subTest(extent=extent):
                delayed = (xs.ravel() == 3.1) & (np.abs(ys.ravel()) < extent)
                actual = expected.copy()
                actual[delayed] += [0.12, 0.0, -0.013]
                warnings = _pit_edges(actual, expected, directions, actual[:, 2], np.ones(xs.size, dtype=bool),
                                      xs.shape[1], settings)
                self.assertEqual(bool(warnings), alerted)
                self.assertTrue(all(item['classification'] == 3 and not item['depth_valid'] for item in warnings))

    def test_near_five_cm_size_disagreement_stays_separate_from_hazard_recall(self):
        target = dict(classification=1, center=[1.0, 0.0, 0.025], size=[0.10, 0.10, 0.05], height=0.05)
        estimate = target | {'observed_height': 0.048, 'height_valid': True}
        score = score_trial_frame([estimate], [target])
        self.assertEqual(score['warned'], 1)
        self.assertEqual(score.get('boundary_size_disagreements'), 1)
        self.assertEqual(score_trial_frame([], [target]).get('boundary_size_disagreements'), 0)
        self.assertEqual(score_trial_frame([estimate | {'observed_height': 0.042}],
                                            [target]).get('boundary_size_disagreements'), 0)

    def test_only_low_transverse_strips_fail_stone_geometry_recheck(self):
        from lidar3d_perception.geometry import default_config
        from lidar3d_perception.surface_detector import _stones

        settings = default_config() | {'surface_recheck_shallow_ridges': True}
        for height, length, wanted in ((0.035, 0.022, False), (0.050, 0.022, True), (0.035, 0.050, True)):
            with self.subTest(height=height, length=length):
                xs, ys = np.meshgrid([0.61, 0.61 + length], np.linspace(-0.05, 0.05, 8))
                residual = np.full(xs.size, height)
                points = np.column_stack((xs.ravel(), ys.ravel(), residual))
                alerts = list(_stones(points, residual, np.zeros(xs.size), np.ones(xs.size, dtype=bool), settings))
                self.assertEqual(bool(alerts), wanted)

    def test_upgrade_publishes_a_supported_grid_at_the_input_stamp(self):
        import rclpy
        from lidar3d_interfaces.msg import RoadSurfaceGrid
        from sensor_msgs.msg import PointCloud2, PointField

        workspace = Path(__file__).resolve().parents[1]
        sys.path.insert(0, str(workspace / 'src/lidar3d_perception/scripts'))
        try:
            from perception_node import PerceptionNode
        finally:
            sys.path.pop(0)
        rclpy.init(args=['--ros-args', '-p', 'config_file:=' + str(workspace / 'config/undulating_perception.yaml'),
                         '-p', 'surface_backend:=local_surface', '-p', 'early_backend:=disabled',
                         '-p', 'nearfield_enabled:=false', '-p', 'publish_local_planes:=false'])
        node = PerceptionNode()
        try:
            grids = []
            node.create_subscription(RoadSurfaceGrid, 'road_surface', grids.append, 10)
            xs, ys = np.meshgrid(np.linspace(0.48, 4.8, 66), np.linspace(-1.9, 1.9, 55))
            azimuth = np.arctan2(ys, xs)
            elevation = np.arctan2(-.60, np.hypot(xs, ys))
            h_idx, v_idx = np.meshgrid(np.arange(xs.shape[1]), np.arange(xs.shape[0]))
            rows = np.zeros(xs.shape, dtype=np.dtype({'names': ['x', 'y', 'z', 'azimuth', 'elevation',
                                                                'horizontal_index', 'vertical_index', 'return_state'],
                'formats': ['<f4'] * 5 + ['<u2', '<u2', 'u1'], 'offsets': [0, 4, 8, 12, 16, 20, 22, 24],
                'itemsize': 28}))
            rows['x'], rows['y'], rows['z'] = xs, ys, 0.0
            rows['azimuth'], rows['elevation'] = azimuth, elevation
            rows['horizontal_index'], rows['vertical_index'] = h_idx, v_idx
            cloud = PointCloud2(height=xs.shape[0], width=xs.shape[1], point_step=28, row_step=28 * xs.shape[1])
            cloud.header.frame_id = 'lidar3d/base'
            cloud.header.stamp.sec = 123
            cloud.fields = [PointField(name=name, offset=rows.dtype.fields[name][1], datatype=tag, count=1)
                            for name, tag in zip(rows.dtype.names, [7] * 5 + [4, 4, 2])]
            cloud.data = rows.tobytes()
            node.cloud(cloud)
            deadline = time.monotonic() + 2.0
            while not grids and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            self.assertTrue(grids, 'road surface topic produced no message')
            msg = grids[0]
            self.assertEqual(msg.header.stamp.sec, 123)
            self.assertEqual(msg.header.frame_id, 'lidar3d/base')
            self.assertGreater(sum(msg.supported), 100)
            self.assertEqual(node.count_publishers('/lidar3d/detections_early'), 0)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
