import math
import tracemalloc
import unittest

import numpy as np
from std_msgs.msg import Header

from lidar3d_perception.surface_model import LocalSurfaceModel, to_road_surface_msg


class SurfaceModelTests(unittest.TestCase):
    def setUp(self):
        self.slope = math.tan(math.radians(7.5))
        xs = np.arange(0.45, 5.05, 0.10)
        ys = np.arange(-2.2, 2.25, 0.10)
        gx, _ = np.meshgrid(xs, ys)
        z = self.slope * (gx - 1.0)
        self.normal = np.array([-self.slope, 0.0, 1.0])
        self.normal /= np.linalg.norm(self.normal)
        normals = np.broadcast_to(self.normal, (*z.shape, 3)).copy()
        self.surface = LocalSurfaceModel(0.45, -2.2, 0.10, z, normals, np.full_like(z, self.slope),
                                         np.zeros_like(z), np.ones(z.shape, bool))

    def test_signed_distance_and_ray_hit_on_inclined_plane(self):
        base = np.array([2.0, 0.0, self.slope])
        points = np.vstack([base, base + 0.05 * self.normal, base - 0.05 * self.normal])
        _, _, dist, supported = self.surface.query_surface(points)
        self.assertTrue(supported.all())
        np.testing.assert_allclose(dist, [0.0, 0.05, -0.05], atol=1e-3)
        origin = np.array([0.12, 0.0, 0.60])
        hits, valid = self.surface.ray_surface_hits((base - origin)[None, :], origin)
        self.assertTrue(valid[0])
        np.testing.assert_allclose(hits[0], base, atol=0.015)

    def test_rays_do_not_use_outside_parallel_or_unsupported_ground(self):
        self.surface.supported[21:24, 14:18] = False
        origin = np.array([2.0, 0.0, 0.60])
        hits, valid = self.surface.ray_surface_hits(
            np.array([[0.0, 0.0, -1.0], [1.0, 0.0, self.slope], [1.0, 0.0, 0.2],
                      [0.0, 0.0, 0.0], [0.0, 20.0, -1.0], [1.0, 0.0, -0.8]]), origin)
        self.assertEqual(valid.tolist(), [False, False, False, False, False, True])
        self.assertTrue(np.isnan(hits[~valid]).all())

    def test_fast_queries_preserve_values_and_reduce_peak_allocation(self):
        rng = np.random.default_rng(432)
        self.surface.elevation += rng.normal(0.0, 0.02, size=self.surface.elevation.shape)
        self.surface.supported[21:24, 14:18] = False
        self.surface.normals[20, 11] = np.nan
        points = rng.uniform([0.35, -2.4, -0.1], [5.15, 2.4, 0.80], size=(80_000, 3))
        points[:5] = [[0.45, -2.2, 0.0], [0.45 - 1e-11, -2.2, 0.2],
                      [2.05, 0.0, 0.3], [np.nan, 0.0, 0.2], [1.0, 0.0, np.inf]]
        peaks = []
        for fast in (False, True):
            self.surface.fast_queries = fast
            tracemalloc.start()
            try:
                values = self.surface.query_surface(points)
                peaks.append(tracemalloc.get_traced_memory()[1])
            finally:
                tracemalloc.stop()
            heights = self.surface._query_height(points[:1200, :2].reshape(40, 30, 2))
            origin = np.array([0.12, 0.0, 0.60])
            hits = self.surface.ray_surface_hits(points[:600] - origin, origin)
            if not fast:
                reference = values + heights + hits
        for before, candidate in zip(reference, values + heights + hits):
            np.testing.assert_allclose(before, candidate, rtol=1e-13, atol=1e-13, equal_nan=True)
        self.assertLess(peaks[1], 0.75 * peaks[0])

    def test_serialization_flattens_cell_masks_in_row_major_order(self):
        hazard = np.zeros_like(self.surface.supported)
        hazard[1, 3] = True
        self.surface.supported[0, 0] = False
        msg = to_road_surface_msg(self.surface, Header(frame_id='base_footprint_3d'), hazard)
        self.assertEqual(msg.header.frame_id, 'base_footprint_3d')
        self.assertEqual((msg.height, msg.width), hazard.shape)
        self.assertEqual(msg.hazard[msg.width + 3], 1)
        self.assertEqual(msg.supported[0], 0)
        self.assertEqual(len(msg.elevation), msg.width * msg.height)
