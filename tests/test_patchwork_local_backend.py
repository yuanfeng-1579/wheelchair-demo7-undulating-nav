import unittest

import numpy as np

from lidar3d_perception.patchwork_local_backend import detect_patchwork_local


class PatchworkLocalBackendTests(unittest.TestCase):
    def test_fast_queries_are_opt_in_for_patchwork(self):
        xs, ys = np.meshgrid(np.linspace(0.5, 4.5, 70), np.linspace(-1.5, 1.5, 55))
        points = np.column_stack((xs.ravel(), ys.ravel(), 0.1 * (xs.ravel() - 0.5)))
        reference = detect_patchwork_local(points)
        candidate = detect_patchwork_local(points, {'surface_fast_queries': True})
        self.assertFalse(getattr(reference['road_surface'], 'fast_queries', False))
        self.assertTrue(getattr(candidate['road_surface'], 'fast_queries', False))
        self.assertEqual(candidate['detections'], reference['detections'])

    def test_tunable_params_and_lattice_origin_preserve_5cm_stone_on_slope(self):
        xs, ys = np.meshgrid(np.linspace(0.5, 4.5, 90), np.linspace(-1.5, 1.5, 65))
        zs = 0.10 * (xs - 0.5)
        stone = (np.abs(xs - 1.8) <= 0.06) & (np.abs(ys) <= 0.06)
        zs = np.where(stone, zs + 0.055, zs)
        points = np.column_stack((xs.ravel(), ys.ravel(), zs.ravel()))
        result = detect_patchwork_local(points, {'enable_negative': True, 'pw_th_dist': 0.04,
                                                 'pw_origin': [0.12, -0.04, 0.62]})
        segmentation = result['ground_segmentation']
        self.assertEqual(segmentation['backend'], 'patchworkpp_local')
        self.assertAlmostEqual(segmentation['th_dist'], 0.04)
        self.assertEqual(segmentation['origin'], [0.12, -0.04, 0.62])
        self.assertGreater(segmentation['ground_count'], 0)
        self.assertTrue(any(item['classification'] == 1 for item in result['detections']))
