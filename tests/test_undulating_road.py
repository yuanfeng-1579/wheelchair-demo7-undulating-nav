import math
import tempfile
import unittest
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

import numpy as np

from lidar3d_sim.undulating_road import (
    LANE_WIDTH_M, ROAD_LENGTH_M, build_undulating_nav_world,
    make_undulating_slice_trial, road_elevation, road_normal,
)


class UndulatingRoadTests(unittest.TestCase):
    def test_elevation_continuity_and_segment_features(self):
        xs = np.linspace(0.0, ROAD_LENGTH_M, 34001)
        zs = road_elevation(xs, np.zeros_like(xs))
        self.assertTrue(np.isfinite(zs).all())
        self.assertLess(np.max(np.abs(np.diff(zs))), 0.005)
        self.assertAlmostEqual(float(road_elevation(1.5, 0.0)), 0.0)
        self.assertGreater(float(road_elevation(23.0, 0.0)), 0.45)
        normal = road_normal(19.0, 0.0)
        self.assertAlmostEqual(math.degrees(math.atan2(-normal[0], normal[2])), 7.5, delta=0.6)
        normal = road_normal(26.0, 0.0)
        self.assertAlmostEqual(math.degrees(math.atan2(-normal[0], normal[2])), -5.5, delta=0.6)
        self.assertAlmostEqual(float(road_elevation(13.5, 0.0)), 0.015, places=4)
        self.assertAlmostEqual(float(road_elevation(15.0, 0.0)), 0.018, places=4)
        self.assertAlmostEqual(float(road_elevation(13.205, 0.0)), 0.005, places=4)

    def test_slice_trial_pit_depth_normal_and_manhole_control(self):
        pit = make_undulating_slice_trial(101, 'concave_up', 'pit_rect', distance=1.5)
        target = pit['truth'][0]
        self.assertEqual(target['classification'], 2)
        self.assertGreaterEqual(target['depth'], 0.05)
        ctrl = make_undulating_slice_trial(102, 'manhole', 'none')
        self.assertEqual(ctrl['truth'], [])

    def test_slice_collision_mesh_is_closed_and_has_real_pit(self):
        control = make_undulating_slice_trial(101, 'concave_up', distance=1.5)
        trial = make_undulating_slice_trial(101, 'concave_up', 'pit_rect', distance=1.5)
        road = trial['meshes'][0]
        edges = Counter(tuple(sorted((face[index], face[(index + 1) % 3])))
                        for face in road['faces'] for index in range(3))
        self.assertEqual(set(edges.values()), {2})
        vertices = np.asarray(road['vertices'])
        center = np.array(trial['truth'][0]['center'])
        normal = np.array(road_normal(16.8 + 0.15, center[1]))
        ctrl_vertices = np.asarray(control['meshes'][0]['vertices'])
        near_xy = np.linalg.norm(vertices[:, :2] - center[:2], axis=1) < 0.025
        near_ctrl = np.linalg.norm(ctrl_vertices[:, :2] - center[:2], axis=1) < 0.035
        diff = (ctrl_vertices[near_ctrl, 2].max() - vertices[near_xy, 2].max()) * normal[2]
        self.assertAlmostEqual(diff, 0.05, delta=0.004)

    def test_stone_contacts_the_road_without_reducing_exposed_core_height(self):
        trial = make_undulating_slice_trial(101, 'flat', 'stone_box')
        vertices = np.asarray(trial['meshes'][1]['vertices'])
        self.assertLess(vertices[:, 2].min(), 0.0)
        self.assertAlmostEqual(vertices[:, 2].max(), 0.05, places=6)

    def test_build_nav_world_generates_matching_map_and_hazards(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            meta = build_undulating_nav_world(output)
            self.assertTrue((output / 'undulating_road.pgm').exists())
            self.assertTrue((output / 'undulating_road.yaml').exists())
            self.assertTrue((output / 'room.sdf').exists())
            self.assertTrue((output / 'truth.json').exists())
            self.assertGreaterEqual(len(meta['truth']), 6)
            self.assertAlmostEqual(meta['lane_width_m'], LANE_WIDTH_M)

    def test_pit_visual_faces_are_contrasting_without_changing_the_collision(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            meta = build_undulating_nav_world(output)
            scene = ET.parse(output / 'room.sdf')
            road = scene.find(".//model[@name='undulating_road']/link[@name='part_0']")
            self.assertEqual(len(road.findall('collision')), 1)
            pits = road.find("./visual[@name='pit_highlight']")
            self.assertIsNotNone(pits)
            color = [float(component) for component in pits.findtext('material/diffuse').split()]
            self.assertGreater(color[2] - color[0], .6)

            def mesh_faces(item):
                lines = Path(item.findtext('geometry/mesh/uri')).read_text().splitlines()
                vertices = [tuple(float(coord) for coord in line.split()[1:]) for line in lines if line.startswith('v ')]
                return Counter(tuple(vertices[int(index) - 1] for index in line.split()[1:])
                               for line in lines if line.startswith('f '))

            colored = mesh_faces(pits)
            road_faces = mesh_faces(road.find("./visual[@name='visual']"))
            self.assertTrue(colored and road_faces)
            self.assertFalse(colored & road_faces)
            self.assertEqual(colored + road_faces, mesh_faces(road.find('collision')))
            pit_vertices = np.array(list(colored)).reshape(-1, 3)
            for item in meta['truth']:
                if item['classification'] == 2:
                    self.assertLess(np.min(np.linalg.norm(pit_vertices[:, :2] - item['center'][:2], axis=1)), .033)

    def test_nav_world_mesh_is_compact_closed_and_geometrically_accurate(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            meta = build_undulating_nav_world(output)
            obj = output / 'undulating_road_0.obj'
            lines = obj.read_text().splitlines()
            vertices = np.array([[float(c) for c in line.split()[1:]] for line in lines if line.startswith('v ')])
            faces = np.array([[int(i) - 1 for i in line.split()[1:]] for line in lines if line.startswith('f ')])
            self.assertLess(len(faces), 120000)
            self.assertLess(obj.stat().st_size, 6_000_000)
            edges = Counter(tuple(sorted((int(face[i]), int(face[(i + 1) % 3]))))
                            for face in faces for i in range(3))
            self.assertEqual(set(edges.values()), {2})
            for cover_x, expected_h in ((13.5, 0.015), (15.0, 0.018)):
                near = np.linalg.norm(vertices[:, :2] - (cover_x, 0.0), axis=1) < 1e-6
                self.assertTrue(near.any())
                self.assertAlmostEqual(float(vertices[near, 2].max()), expected_h, places=5)
            for item in meta['truth']:
                if item['classification'] == 2:
                    center = np.array(item['center'][:2])
                    near = np.linalg.norm(vertices[:, :2] - center, axis=1) < 0.04
                    self.assertTrue(near.any())
                    expected_road = float(road_elevation(center[0], center[1]))
                    normal = np.array(road_normal(center[0], center[1]))
                    depth = (expected_road - float(vertices[near, 2].min())) * normal[2]
                    self.assertAlmostEqual(depth, item['depth'], delta=0.004)
            # Check midpoint sagittal accuracy along S1 wave, S1 trough, S3 concave toe, S4 convex crest
            top_faces = faces[vertices[faces, 2].min(axis=1) > -0.20]
            midpoints = vertices[top_faces].mean(axis=1)
            in_pit = np.zeros(len(midpoints), dtype=bool)
            for item in meta['truth']:
                if item['classification'] == 2:
                    fp = np.array(item['footprint'])
                    in_pit |= ((midpoints[:, 0] >= fp[:, 0].min() - 0.03) & (midpoints[:, 0] <= fp[:, 0].max() + 0.03)
                               & (midpoints[:, 1] >= fp[:, 1].min() - 0.03) & (midpoints[:, 1] <= fp[:, 1].max() + 0.03))
            in_cover_rim = np.zeros(len(midpoints), dtype=bool)
            for cover_x in (13.5, 15.0):
                r = np.hypot(midpoints[:, 0] - cover_x, midpoints[:, 1])
                in_cover_rim |= (r >= 0.25) & (r <= 0.33)
            road_mids = midpoints[~in_pit & ~in_cover_rim]
            analytic = road_elevation(road_mids[:, 0], road_mids[:, 1])
            self.assertLess(float(np.max(np.abs(road_mids[:, 2] - analytic))), 0.002)
