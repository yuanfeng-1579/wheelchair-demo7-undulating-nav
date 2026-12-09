"""Independent analytic road, closed collision meshes, and offline labels."""

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

from .terrain_trials import make_trial, write_entity


ROAD_LENGTH_M = 34.0
LANE_WIDTH_M = 4.0
DEFAULT_SPAWN = (1.5, 0.0, 0.15, 0.0)
DEFAULT_GOAL = (32.0, 0.0)
_MAP_RESOLUTION = 0.05
_UP = math.tan(math.radians(7.5))
_DOWN = math.tan(math.radians(5.5))
_CROSS = math.tan(math.radians(2.5))
_SLICE_FEATURES = dict(flat=3.0, wave=7.6, trough=10.6, manhole=13.5,
                       concave_up=16.8, convex_down=24.2, cross_slope=14.2)
_DEFAULT_HAZARDS = (
    ('stone_irregular', 3.8, 0.2), ('pit_bowl', 7.7, -0.45),
    ('stone_box', 11.4, 0.36), ('pit_rect', 15.7, -0.38),
    ('stone_irregular', 17.5, 0.25), ('pit_rect', 24.0, 0.28),
    ('stone_box', 28.3, -0.25), ('pit_bowl', 30.0, 0.38),
)


def _smooth(value):
    coord = np.clip(value, 0.0, 1.0)
    return coord * coord * (3.0 - 2.0 * coord)


def _ramp_integral(x, start, width=0.40):
    offset = x - start
    return np.clip(offset, 0.0, width) ** 2 / (2.0 * width) + np.maximum(offset - width, 0.0)


def road_elevation(x, y):
    x, y = np.broadcast_arrays(np.asarray(x, dtype=float), np.asarray(y, dtype=float))
    wave = 0.04 * np.sin(2.0 * np.pi * (x - 5.0) / 4.0)
    wave *= _smooth((x - 5.0) / 0.65) * _smooth((12.0 - x) / 0.75)
    trough = -0.045 * np.cos(np.pi / 2.0 * np.clip((x - 10.6) / 1.10, -1.0, 1.0)) ** 2
    cross = _CROSS * y * _smooth((x - 12.0) / 0.8) * _smooth((16.5 - x) / 0.8)
    cover = np.zeros_like(x)
    for center, height in ((13.5, 0.015), (15.0, 0.018)):
        cover += np.clip(0.30 - np.hypot(x - center, y), 0.0, height)
    uphill = _UP * (_ramp_integral(x, 16.5) - _ramp_integral(x, 21.6))
    downhill = _DOWN * (_ramp_integral(x, 24.0) - _ramp_integral(x, 28.6))
    return wave + trough + cross + cover + uphill - downhill


def _surface_normals(elevation, x, y):
    step = 0.0001
    grad_x = (elevation(x + step, y) - elevation(x - step, y)) / (2 * step)
    grad_y = (elevation(x, y + step) - elevation(x, y - step)) / (2 * step)
    normals = np.stack((-grad_x, -grad_y, np.ones_like(grad_x)), axis=-1)
    return normals / np.linalg.norm(normals, axis=-1, keepdims=True)


def road_normal(x, y):
    return tuple(_surface_normals(road_elevation, x, y))


def _border(bounds, width):
    x0, x1, y0, y1 = bounds
    return ([y0 * width + col for col in range(x0, x1 + 1)]
            + [row * width + x1 for row in range(y0 + 1, y1 + 1)]
            + [y1 * width + col for col in range(x1 - 1, x0 - 1, -1)]
            + [row * width + x0 for row in range(y1 - 1, y0, -1)])


def _axes(bounds, pits, covers, step, *, pit_step=0.0125, cover_step=0.004):
    steps = (step, step) if isinstance(step, (int, float)) else tuple(step)
    axes = []
    for axis, (lo, hi) in enumerate((bounds[:2], bounds[2:])):
        samples = np.linspace(lo, hi, math.ceil((hi - lo) / steps[axis]) + 1)
        for pit in pits:
            start, end = pit['bounds'][axis * 2:axis * 2 + 2]
            samples = np.concatenate((samples, np.linspace(start, end, math.ceil((end - start) / pit_step) + 1)))
        for cover in covers:
            start, end = max(lo, cover[axis] - 0.30), min(hi, cover[axis] + 0.30)
            if start < end:
                samples = np.concatenate((samples, np.linspace(start, end, math.ceil((end - start) / cover_step) + 1)))
        axes.append(np.unique(np.round(samples, 9)))
    return axes


def _road_mesh(elevation, bounds, pits, step, covers=(), *, tag_pit_faces=False, pit_step=0.0125, cover_step=0.004):
    xs, ys = _axes(bounds, pits, covers, step, pit_step=pit_step, cover_step=cover_step)
    gx, gy = np.meshgrid(xs, ys)
    height = elevation(gx, gy)
    width = len(xs)
    corners = np.arange(gx.size).reshape(gx.shape)[:-1, :-1]
    used_top = np.ones(corners.shape, dtype=bool)
    pit_top = np.zeros_like(used_top) if tag_pit_faces else None
    vertex_count = gx.size
    additional_vertices = []
    additional_faces = []
    for pit in pits:
        x0, x1, y0, y1 = pit['bounds']
        start_x, end_x = np.searchsorted(xs, np.round((x0, x1), 9))
        start_y, end_y = np.searchsorted(ys, np.round((y0, y1), 9))
        row_slice, col_slice = slice(start_y, end_y + 1), slice(start_x, end_x + 1)
        sub_x, sub_y = gx[row_slice, col_slice], gy[row_slice, col_slice]
        normals = _surface_normals(elevation, sub_x, sub_y)
        depth = pit['depth']
        if pit['kind'] == 'pit_bowl':
            radius = np.hypot(2 * (sub_x - (x0 + x1) / 2) / (x1 - x0),
                              2 * (sub_y - (y0 + y1) / 2) / (y1 - y0))
            depth = depth * (1.0 - _smooth((radius - 0.5) / 0.5))
        floor = elevation(sub_x + depth * normals[..., 0], sub_y + depth * normals[..., 1])
        floor -= depth * normals[..., 2]
        if pit['kind'] == 'pit_bowl':
            if pit_top is not None:
                recessed = height[row_slice, col_slice] - floor > .001
                pit_top[start_y:end_y, start_x:end_x] = (
                    recessed[:-1, :-1] | recessed[1:, :-1] | recessed[:-1, 1:] | recessed[1:, 1:])
            height[row_slice, col_slice] = floor
            continue
        used_top[start_y:end_y, start_x:end_x] = False
        additional_vertices.extend(np.column_stack((sub_x.ravel(), sub_y.ravel(), floor.ravel())).tolist())
        floor_width = sub_x.shape[1]
        floor_starts = (np.arange(sub_x.size).reshape(sub_x.shape)[:-1, :-1] + vertex_count).ravel()
        additional_faces.extend(_triangulate(floor_starts, floor_width).tolist())
        rim = _border((start_x, end_x, start_y, end_y), width)
        floor_rim = [vertex_count + item for item in _border((0, end_x - start_x, 0, end_y - start_y), floor_width)]
        for upper_a, upper_b, lower_a, lower_b in zip(rim, rim[1:] + rim[:1], floor_rim, floor_rim[1:] + floor_rim[:1]):
            additional_faces.extend(((upper_a, upper_b, lower_b), (upper_a, lower_b, lower_a)))
        vertex_count += sub_x.size
    vertices = np.column_stack((gx.ravel(), gy.ravel(), height.ravel())).tolist() + additional_vertices
    faces = _triangulate(corners[used_top], width).tolist() + additional_faces
    outer = _border((0, width - 1, 0, len(ys) - 1), width)
    floor_z = float(np.min(height)) - 0.40
    vertices.extend([vertices[index][:2] + [floor_z] for index in outer])
    base_center = len(vertices)
    vertices.append([(xs[0] + xs[-1]) / 2, (ys[0] + ys[-1]) / 2, floor_z])
    for offset, upper_a in enumerate(outer):
        next_offset = (offset + 1) % len(outer)
        upper_b, lower_a, lower_b = outer[next_offset], vertex_count + offset, vertex_count + next_offset
        faces.extend(((upper_a, lower_a, lower_b), (upper_a, lower_b, upper_b), (lower_b, lower_a, base_center)))
    face_indices = np.asarray(faces)
    used, remapped = np.unique(face_indices, return_inverse=True)
    result = dict(role='ground', vertices=[vertices[index] for index in used],
                  faces=remapped.reshape(face_indices.shape).tolist())
    if pit_top is not None:
        top = np.repeat(pit_top[used_top], 2)
        result['pit_faces'] = np.r_[top, np.ones(len(additional_faces), bool),
                                    np.zeros(len(faces) - len(top) - len(additional_faces), bool)]
    return result


def _triangulate(corners, width):
    return np.stack((corners, corners + 1, corners + width + 1,
                     corners, corners + width + 1, corners + width), axis=-1).reshape(-1, 3)


def _terrain_trial(seed, kind, distance, lateral, dimensions, elevation):
    label_kind, shape = kind.split('_', 1)
    planar = make_trial(seed, distance, label_kind, 'rectangle' if shape == 'rect' else shape, dimensions,
                        road_plane=(0.0, 0.0, 0.0))
    target = planar['truth'][0]
    center_x, center_y = target['center'][:2]
    if lateral is not None:
        center_y = lateral
    length, width, height = target['size']
    center_height = float(elevation(center_x, center_y))
    if label_kind == 'stone':
        mesh = next(item for item in planar['meshes'] if item['role'] == 'stone')
        vertices = np.array(mesh['vertices'])
        vertices[:, 1] += center_y - target['center'][1]
        normals = _surface_normals(elevation, vertices[:, 0], vertices[:, 1])
        offsets = vertices[:, 2].copy()
        offsets[:len(vertices) // 2] -= 0.002
        vertices[:, 2] = elevation(vertices[:, 0], vertices[:, 1]) + offsets / normals[:, 2]
        mesh['vertices'] = vertices.tolist()
        target['center'] = [center_x, center_y, center_height + height / 2]
        target['footprint'] = vertices[:len(vertices) // 2, :2].tolist()
        return target, mesh, None
    target['center'] = [center_x, center_y, center_height - height / 2]
    x0, x1 = distance, distance + length
    y0, y1 = center_y - width / 2, center_y + width / 2
    target['footprint'] = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    return target, None, dict(bounds=(x0, x1, y0, y1), depth=target['depth'], kind=kind)


def make_undulating_slice_trial(seed, terrain_kind, hazard_kind='none', distance=1.5, dimensions=None, yaw_offset_deg=0.0):
    if terrain_kind not in _SLICE_FEATURES:
        raise ValueError(f'unknown terrain: {terrain_kind}')
    if hazard_kind not in ('none', 'stone_box', 'stone_irregular', 'pit_rect', 'pit_bowl'):
        raise ValueError(f'unknown hazard: {hazard_kind}')
    anchor = _SLICE_FEATURES[terrain_kind] - distance
    yaw = math.radians(yaw_offset_deg)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    if terrain_kind == 'flat':
        def elevation(x, y):
            return np.zeros(np.broadcast(x, y).shape)
    elif terrain_kind == 'cross_slope':
        def elevation(x, y):
            return _CROSS * (x * sine + y * cosine)
    else:
        def elevation(x, y):
            return road_elevation(anchor + x * cosine - y * sine, x * sine + y * cosine)
    truth, obstacles, pits = [], [], []
    if hazard_kind != 'none':
        target, stone, pit = _terrain_trial(seed, hazard_kind, distance, None, dimensions, elevation)
        truth.append(target)
        if stone is not None:
            obstacles.append(stone)
        if pit is not None:
            pits.append(pit)
    covers = () if terrain_kind in ('flat', 'cross_slope') else (
        ((13.5 - anchor) * cosine, -(13.5 - anchor) * sine),
        ((15.0 - anchor) * cosine, -(15.0 - anchor) * sine),
    )
    mesh = _road_mesh(elevation, (-2.0, 8.0, -5.0, 5.0), pits, 0.04, covers)
    return dict(seed=int(seed), terrain_kind=terrain_kind, hazard_kind=hazard_kind,
                yaw_offset_deg=float(yaw_offset_deg), anchor_x=float(anchor),
                spawn_z=float(elevation(0.0, 0.0)), meshes=[mesh, *obstacles], truth=truth)


def _wall_boxes():
    yield (0.0, ROAD_LENGTH_M, -2.15, -2.0)
    yield (0.0, ROAD_LENGTH_M, 2.0, 2.15)
    yield (-0.15, 0.0, -2.15, 2.15)
    yield (ROAD_LENGTH_M, ROAD_LENGTH_M + 0.15, -2.15, 2.15)
    for pos, side in ((3.0, 1), (7.25, -1), (10.75, 1), (15.2, -1), (18.9, 1),
                      (23.5, -1), (26.45, 1), (30.9, -1)):
        yield (pos, pos + 0.15, 1.85, 2.0) if side > 0 else (pos, pos + 0.15, -2.0, -1.85)


def _write_walls(world, output_dir):
    resolution = _MAP_RESOLUTION
    min_x, min_y, max_x, max_y = -0.5, -2.5, 34.5, 2.5
    xs = np.arange(min_x + resolution / 2, max_x, resolution)
    ys = np.arange(max_y - resolution / 2, min_y, -resolution)
    pixels = np.full((len(ys), len(xs)), 254, dtype=np.uint8)
    walls = []
    for index, (x0, x1, y0, y1) in enumerate(_wall_boxes()):
        walls.append([x0, x1, y0, y1])
        pixels[np.ix_((ys > y0) & (ys < y1), (xs > x0) & (xs < x1))] = 0
        model = ET.SubElement(world, 'model', name=f'wall_{index}')
        ET.SubElement(model, 'static').text = 'true'
        link = ET.SubElement(model, 'link', name='wall')
        ET.SubElement(link, 'pose').text = f'{(x0 + x1) / 2} {(y0 + y1) / 2} 0.55 0 0 0'
        for tag in ('collision', 'visual'):
            item = ET.SubElement(link, tag, name=tag)
            box = ET.SubElement(ET.SubElement(item, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = f'{x1 - x0} {y1 - y0} 1.7'
    with (output_dir / 'undulating_road.pgm').open('xb') as handle:
        handle.write(f'P5\n{len(xs)} {len(ys)}\n255\n'.encode() + pixels.tobytes())
    with (output_dir / 'undulating_road.yaml').open('x') as handle:
        yaml.safe_dump(dict(image='undulating_road.pgm', resolution=resolution, origin=[min_x, min_y, 0.0],
                            negate=0, occupied_thresh=0.65, free_thresh=0.196), handle)
    return walls


def _color_pit_visuals(model, road, output_dir):
    selected = road['pit_faces']
    if not selected.any():
        return
    link = model.find("link[@name='part_0']")
    surface = link.find("visual[@name='visual']")
    pits = ET.SubElement(link, 'visual', name='pit_highlight')
    geometry = ET.SubElement(ET.SubElement(pits, 'geometry'), 'mesh')
    ET.SubElement(geometry, 'uri')
    material = ET.SubElement(pits, 'material')
    ET.SubElement(material, 'ambient').text = '.02 .65 .90 1'
    ET.SubElement(material, 'diffuse').text = '.02 .78 1 1'
    ET.SubElement(material, 'emissive').text = '0 .15 .25 1'
    vertices, faces = np.asarray(road['vertices']), np.asarray(road['faces'])
    for visual, mask, name in ((surface, ~selected, 'road_surface_visual'), (pits, selected, 'pit_highlight_visual')):
        triangles = faces[mask]
        used, remapped = np.unique(triangles, return_inverse=True)
        path = output_dir / f'{name}.obj'
        with path.open('x') as stream:
            stream.writelines('v ' + ' '.join(map(str, row)) + '\n' for row in vertices[used])
            stream.writelines('f ' + ' '.join(map(str, row)) + '\n' for row in remapped.reshape(-1, 3) + 1)
        visual.find('geometry/mesh/uri').text = str(path.resolve())


def build_undulating_nav_world(output_dir, hazards=None):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    entries = ([dict(kind=kind, distance=distance, lateral=lateral) for kind, distance, lateral in _DEFAULT_HAZARDS]
               if hazards is None else hazards)
    truth, obstacles, pits = [], [], []
    for index, entry in enumerate(entries):
        target, stone, pit = _terrain_trial(entry.get('seed', index), entry['kind'], entry['distance'],
                                           entry.get('lateral'), entry.get('dimensions'), road_elevation)
        target['id'] = f'hazard_{index:02d}'
        truth.append(target)
        if stone is not None:
            obstacles.append(stone)
        if pit is not None:
            pits.append(pit)
    road = _road_mesh(road_elevation, (0.0, ROAD_LENGTH_M, -2.0, 2.0), pits, (0.10, 0.20),
                      covers=((13.5, 0.0), (15.0, 0.0)), tag_pit_faces=True, pit_step=0.025, cover_step=0.025)
    sdf = ET.Element('sdf', version='1.6')
    world = ET.SubElement(sdf, 'world', name='undulating_road')
    light = ET.SubElement(world, 'light', name='sun', type='directional')
    ET.SubElement(light, 'direction').text = '-0.4 0.2 -1'
    ET.SubElement(light, 'diffuse').text = '0.9 0.9 0.9 1'
    entity = write_entity(dict(meshes=[road, *obstacles]), output_dir, 'undulating_road')
    model = ET.fromstring(entity).find('model')
    _color_pit_visuals(model, road, output_dir)
    world.append(model)
    walls = _write_walls(world, output_dir)
    ET.indent(sdf)
    with (output_dir / 'room.sdf').open('xb') as handle:
        ET.ElementTree(sdf).write(handle, encoding='utf-8', xml_declaration=True)
    metadata = dict(lane_width_m=LANE_WIDTH_M, road_length_m=ROAD_LENGTH_M, spawn=DEFAULT_SPAWN,
                    goal=DEFAULT_GOAL, truth=truth, walls=walls)
    with (output_dir / 'truth.json').open('x') as handle:
        json.dump(metadata, handle, indent=2)
    return metadata
