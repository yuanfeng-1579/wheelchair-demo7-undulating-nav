import unittest

import numpy as np

from lidar3d_perception.local_surface import detect_local_surface
from lidar3d_sim.undulating_road import road_elevation


def _sample_surface(x_range, extra_fn=None):
    xs, ys = np.meshgrid(np.linspace(*x_range, 160), np.linspace(-2.0, 2.0, 110))
    zs = road_elevation(xs, ys)
    if extra_fn is not None:
        zs += extra_fn(xs, ys)
    return np.column_stack(((xs - x_range[0] + 0.5).ravel(), ys.ravel(), zs.ravel()))


class LocalSurfacePerceptionTests(unittest.TestCase):
    def test_concave_ramp_toe_without_hazard_produces_no_false_stone(self):
        result = detect_local_surface(_sample_surface((15.5, 20.0)), {'enable_negative': True})
        self.assertTrue(result['reference_reliable'])
        self.assertEqual(result['detections'], [])
        wider = np.array([[2.5, -1.9, 0.1], [2.5, 1.9, 0.1]])
        self.assertTrue(result['road_surface'].query_surface(wider)[3].all())

    def test_stone_on_concave_ramp_toe_is_still_detected(self):
        def stone(xs, ys):
            return np.where((np.abs(xs - 16.6) <= 0.06) & (np.abs(ys) <= 0.06), 0.055, 0.0)

        result = detect_local_surface(_sample_surface((15.5, 20.0), stone), {'enable_negative': True})
        stones = [item for item in result['detections'] if item['classification'] == 1]
        self.assertEqual(len(stones), 1)
        self.assertAlmostEqual(stones[0]['center'][0], 1.6, delta=0.1)

    def test_passable_manhole_and_short_trough_no_false_alarm(self):
        for start in (8.5, 12.5, 22.5):
            with self.subTest(start=start):
                result = detect_local_surface(_sample_surface((start, start + 4.5)), {'enable_negative': True})
                self.assertTrue(result['reference_reliable'])
                self.assertEqual(result['detections'], [])

    def test_pit_at_convex_break_is_not_flattened_or_marked_free_without_a_current_scan(self):
        def pit(xs, ys):
            return np.where((np.abs(xs - 24.3) <= 0.15) & (np.abs(ys) <= 0.15), -0.05, 0.0)

        result = detect_local_surface(_sample_surface((22.5, 27.0), pit), {'enable_negative': True})
        pits = [item for item in result['detections'] if item['classification'] == 3]
        self.assertEqual(len(pits), 1)
        self.assertAlmostEqual(pits[0]['center'][0], 2.3, delta=0.10)
        self.assertFalse(pits[0]['depth_valid'])
        self.assertNotIn(0, result['risk_grid']['data'])
