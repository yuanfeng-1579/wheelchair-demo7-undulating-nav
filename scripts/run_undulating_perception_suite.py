#!/usr/bin/python3
"""Capture isolated native 3D LiDAR frames; truth never enters the ROS graph."""

import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
import yaml

from lidar3d_interfaces.msg import ScanFrame
from lidar3d_sim.scene import make_world
from lidar3d_sim.terrain_trials import write_entity
from lidar3d_sim.undulating_road import build_undulating_nav_world, make_undulating_slice_trial, road_elevation


WORKSPACE = Path(__file__).resolve().parents[1]
CONFIG = WORKSPACE / 'config/undulating_perception.yaml'
MOUNT = np.array([0.12, 0.0, 0.60])
DOMAIN = '87'
MASTER = 'http://127.0.0.1:22655'
TERRAINS = ('flat', 'wave', 'trough', 'manhole', 'concave_up', 'convex_down', 'cross_slope')
PASSABLE = ('manhole', 'trough', 'concave_up', 'convex_down', 'cross_slope')
HAZARDS = ('stone_box', 'stone_irregular', 'pit_rect', 'pit_bowl')
SEED_BASE = dict(dev=710000, eval_hazards=810000, eval_passable=820000, eval_dynamic=830000,
                 supplement_dev=730000, supplement_eval=850000, wall_eval=870000, wall_holdout=875000)
WALL_COHORTS = ('wall_eval', 'wall_holdout')


def _cases(cohort, seed_base):
    if cohort in WALL_COHORTS:
        poses = ((.9, 1.28, 10., 2.39), (5.1, -1.32, -6., 7.05), (22.05, -1.36, -9., 23.62))
        if cohort == 'wall_holdout':
            poses = ((1.04, 1.34, 7., 2.70), (5.43, -1.38, -8., 7.15), (21.95, -1.28, -12., 23.55))
        return [dict(id=f'wall_{index}_{kind}', seed=seed_base + index, dynamic=False,
                     pose=[x, y, yaw], hazard_kind=kind, hazard_x=hx)
                for index, (x, y, yaw, hx) in enumerate(poses) for kind in ('none', 'stone_box', 'pit_rect')]
    if cohort == 'dev':
        specs = [(terrain, kind, distance) for terrain in TERRAINS
                 for kind, distance in (('none', 2.2), ('stone_box', 1.5), ('pit_rect', 3.0))]
    elif cohort == 'eval_hazards':
        specs = [(terrain, kind, distance) for terrain in TERRAINS for kind in HAZARDS for distance in (1.5, 3.0)]
    elif cohort == 'eval_passable':
        specs = [(terrain, 'none', 2.0) for terrain in PASSABLE for _ in range(20)]
    elif cohort in ('supplement_dev', 'supplement_eval'):
        specs = ([('convex_down', kind, 3.0) for kind in ('pit_rect', 'pit_bowl') for _ in range(3)]
                 + [('concave_up', kind, 1.5) for kind in HAZARDS]
                 + [('concave_up', 'none', 2.0)] * 20
                 + [('manhole', 'none', 2.0)] * 6
                 + [('flat', 'none', 2.0), ('wave', 'none', 2.0)])
        specs += [('manhole', 'none', 3.35, True), ('concave_up', 'stone_box', 3.30, True),
                  ('convex_down', 'pit_bowl', 3.55, True)]
    else:
        specs = [('wave', 'stone_irregular', 3.25), ('trough', 'none', 3.30), ('manhole', 'none', 3.35),
                 ('concave_up', 'stone_box', 3.30), ('convex_down', 'pit_rect', 3.40),
                 ('convex_down', 'pit_bowl', 3.55)]
    cases = []
    for index, (terrain, kind, distance, *mode) in enumerate(specs):
        seed = seed_base + index
        rng = np.random.default_rng(seed)
        dynamic = cohort == 'eval_dynamic' or bool(mode and mode[0])
        yaw = 0.0 if dynamic or terrain == 'flat' else float(rng.uniform(-12, 12))
        if terrain == 'cross_slope':
            yaw = float(rng.uniform(18, 37)) * rng.choice([-1, 1])
        if kind == 'none' and not dynamic:
            distance = float(distance + rng.uniform(-0.30, 0.35))
        cases.append(dict(id=f'c{index:03d}_{terrain}_{kind}', seed=seed, terrain_kind=terrain,
                          hazard_kind=kind, distance=distance, yaw_offset_deg=yaw, dynamic=dynamic))
    return cases


def _store_json(path, payload):
    with path.open('x') as output:
        json.dump(payload, output, indent=2, allow_nan=False)


def _prepare_case(directory, case, config):
    xml, _ = make_world(config, 'void')
    root = ET.fromstring(xml)
    world = root.find('world')
    rig = world.find('model[@name="lidar3d_static_sensor"]')
    rig.find('link/sensor/pose').text = '0.12 0 0.60 0 0 0'
    rig.find('link/sensor/plugin/frame_name').text = 'undulating_test_lidar'
    if 'pose' in case:
        x, y, yaw = case['pose']
        kind = case['hazard_kind']
        hazards = [] if kind == 'none' else [
            dict(seed=case['seed'], kind=kind, distance=case['hazard_x'], lateral=math.copysign(1.58, y),
                 dimensions=dict(length=.10, width=.10, height=.05) if kind == 'stone_box'
                 else dict(length=.30, width=.30, depth=.05))]
        build_undulating_nav_world(directory, hazards=hazards)
        wall_world = ET.parse(directory / 'room.sdf').getroot().find('world')
        world.extend(wall_world.findall('model'))
        ET.SubElement(rig, 'pose').text = f'{x} {y} {float(road_elevation(x, y))} 0 0 {math.radians(yaw)}'
        world_path = directory / 'world.sdf'
        with world_path.open('xb') as output:
            ET.ElementTree(root).write(output, encoding='utf-8')
        return world_path, 6

    trial = make_undulating_slice_trial(case['seed'], case['terrain_kind'], case['hazard_kind'],
                                        case['distance'], yaw_offset_deg=case['yaw_offset_deg'])
    delay, speed = 0.65, 0.60
    limit = case['distance'] + 0.65
    if case['dynamic']:
        anchor = trial['anchor_x']
        xs = np.linspace(0.0, limit, math.ceil(limit/0.02) + 1)
        z = road_elevation(anchor + xs, 0.0)
        pitch = -np.arctan((road_elevation(anchor + xs + .001, 0.) - road_elevation(anchor + xs - .001, 0.)) / .002)
        ET.SubElement(rig, 'pose').text = f'0 0 {z[0]} 0 {pitch[0]} 0'
        plugin = ET.SubElement(rig, 'plugin', name='motion_3d', filename='liblidar3d_test_motion_3d.so')
        ET.SubElement(plugin, 'speed').text = str(speed)
        ET.SubElement(plugin, 'start_delay_s').text = str(delay)
        ET.SubElement(plugin, 'waypoints').text = ' '.join(f'{x:.6f} {h:.8f} {p:.8f}' for x, h, p in zip(xs, z, pitch))
    else:
        ET.SubElement(rig, 'pose').text = f'0 0 {trial["spawn_z"]} 0 0 0'
    geometry = ET.fromstring(write_entity(trial, directory, 'native_terrain'))
    world.append(geometry.find('model'))
    ET.indent(root)
    world_path = directory / 'world.sdf'
    with world_path.open('xb') as output:
        ET.ElementTree(root).write(output, encoding='utf-8')
    offline = {key: value for key, value in trial.items() if key != 'meshes'}
    _store_json(directory / 'truth.json', offline)
    return world_path, (math.ceil((delay + limit/speed) * 10) + 1 if case['dynamic'] else 3)


def _stamp(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Recorder(Node):
    def __init__(self):
        super().__init__('undulating_native_recorder', namespace='/lidar3d')
        self.scan, self.cloud, self.readback, self.trace = {}, {}, {}, {}
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(ScanFrame, 'scan', self._scan, qos)
        self.create_subscription(PointCloud2, 'points', self._cloud, qos)
        self.create_subscription(DiagnosticArray, 'sim_sensor_info', self._readback,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(DiagnosticArray, 'motion_trace', self._trace, qos)

    def _scan(self, message):
        if _stamp(message) >= 250_000_000:
            self.scan[_stamp(message)] = int(message.sequence)

    def _cloud(self, message):
        if _stamp(message) >= 250_000_000:
            self.cloud[_stamp(message)] = (serialize_message(message), time.monotonic_ns())

    def _readback(self, message):
        if message.status and _stamp(message) >= 250_000_000:
            self.readback[_stamp(message)] = {item.key: item.value for item in message.status[0].values}

    def _trace(self, message):
        if message.status:
            self.trace[_stamp(message)] = {item.key: item.value for item in message.status[0].values}

    def block(self, length):
        complete = sorted(self.scan.keys() & self.cloud.keys() & self.readback.keys())
        start = 0
        for index, stamp in enumerate(complete):
            if index and (self.scan[stamp] != self.scan[complete[index - 1]] + 1
                          or not 85_000_000 <= stamp - complete[index - 1] <= 115_000_000):
                start = index
            if index - start + 1 == length:
                return complete[start:index + 1]
        return []

    def save(self, directory, stamps, partial=False):
        readback = [self.readback[stamp] for stamp in stamps]
        arrays = {}
        if stamps:
            rpy = np.array([[float(item['world_' + axis]) for axis in ('roll', 'pitch', 'yaw')] for item in readback])
            position = np.array([[float(item['world_' + axis]) for axis in 'xyz'] for item in readback])
            rot = Rotation.from_euler('xyz', rpy)
            arrays.update(world_translation=position - rot.apply(MOUNT), world_quaternion=rot.as_quat(),
                          stamp_ns=np.asarray(stamps, dtype=np.int64),
                          sequence=np.asarray([self.scan[stamp] for stamp in stamps], dtype=np.int64),
                          publish_steady_ns=np.asarray([int(item['pointcloud_publish_steady_ns']) for item in readback]),
                          capture_steady_ns=np.asarray([self.cloud[stamp][1] for stamp in stamps]),
                          serialized=np.stack([np.frombuffer(self.cloud[stamp][0], 'u1') for stamp in stamps]))
        suffix = '_partial' if partial else ''
        with (directory / f'native_points{suffix}.npz').open('xb') as output:
            np.savez_compressed(output, **arrays)
        _store_json(directory / f'capture{suffix}.json', dict(stamps=stamps, native_readback=readback, motion_trace=self.trace))


def _capture(directory, case, config):
    path, frame_count = _prepare_case(directory, case, config)
    environment = os.environ.copy()
    environment.pop('DISPLAY', None)
    environment.pop('XAUTHORITY', None)
    environment['GAZEBO_PLUGIN_PATH'] = str(WORKSPACE / 'install/lidar3d_sim/lib') + ':' + environment.get('GAZEBO_PLUGIN_PATH', '')
    command = ['gzserver', '--verbose', str(path), '--seed=' + str(case['seed']), '-s', 'libgazebo_ros_init.so']
    _store_json(directory / 'gazebo_command.json', command)
    recorder = Recorder()
    error = None
    with (directory / 'gazebo.log').open('x') as log:
        proc = subprocess.Popen(command, cwd=directory, env=environment, stdout=log, stderr=subprocess.STDOUT)
        started = time.monotonic()
        stamps = []
        try:
            deadline = started + (180.0 if case['dynamic'] else 45.0)
            while not stamps and time.monotonic() < deadline and proc.poll() is None:
                rclpy.spin_once(recorder, timeout_sec=0.04)
                stamps = recorder.block(frame_count)
            if not stamps:
                raise RuntimeError(f'no consecutive readback block of {frame_count} scans')
            for stamp in stamps:
                values = recorder.readback[stamp]
                if (values['physical_ray_count'] != '46080' or values['focused_lattice'] != '1'
                        or values['gpu_ray_backend'] != '0' or int(values['pointcloud_publish_steady_ns']) <= 0):
                    raise RuntimeError(f'wrong native sensor readback at {stamp}')
            if case['dynamic'] and (not recorder.trace or
                    np.ptp([float(recorder.readback[stamp]['world_pitch']) for stamp in stamps]) < 0.015):
                raise RuntimeError('dynamic capture lacks real pitch change or motion trace')
            recorder.save(directory, stamps)
        except Exception as exc:
            error = repr(exc)
            partial = sorted(recorder.cloud.keys() & recorder.scan.keys() & recorder.readback.keys())
            recorder.save(directory, partial, partial=True)
        finally:
            stop = time.monotonic()
            timed_out = False
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=12)
            except subprocess.TimeoutExpired:
                timed_out = True
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=5)
            recorder.destroy_node()
            _store_json(directory / 'shutdown.json', dict(returncode=proc.returncode, shutdown_seconds=time.monotonic()-stop,
                        timeout=timed_out, capture_seconds=stop-started, error=error, frames=len(stamps)))
    return error is None and not timed_out


def _collect(root):
    manifest = json.loads((root / 'manifest.json').read_text())
    rclpy.init()
    failures = []
    try:
        for index, case in enumerate(manifest['cases']):
            directory = root / case['id']
            directory.mkdir()
            try:
                complete = _capture(directory, case, manifest['sensor_config'])
            except Exception as exc:
                _store_json(directory / 'runner_error.json', dict(error=repr(exc)))
                complete = False
            if not complete:
                failures.append(case['id'])
            print(f'[{index + 1}/{len(manifest["cases"])}] {case["id"]}: {"captured" if complete else "failed"}', flush=True)
            if index == 0 and not complete and manifest['cohort'] not in WALL_COHORTS:
                break
    finally:
        rclpy.try_shutdown()
    _store_json(root / 'collection.json', dict(complete=not failures, failures=failures))
    return 1 if failures else 0


def _scope(root):
    workspace_tmp = WORKSPACE / 'tmp'
    workspace_tmp.mkdir(exist_ok=True)
    with (workspace_tmp / 'undulating_sim.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('independent undulating simulation already active') from exc
        available = next(int(row.split()[1]) for row in Path('/proc/meminfo').read_text().splitlines()
                         if row.startswith('MemAvailable:'))
        budget = min(7, available // (1024 * 1024) - 3)
        _store_json(root / 'resource_gate.json', dict(available_kib=available, min_kib=8 * 1024 * 1024,
                                                     passed=budget >= 5, scope_budget_gib=budget))
        if budget < 5:
            print(f'Available RAM {available/1048576:.2f} GiB < 8 GiB; Gazebo was not started.', flush=True)
            return 69
        unit = 'lidar3d-undulating-' + root.name.rsplit('_', 1)[-1]
        command = ['systemd-run', '--user', '--scope', '--quiet', '--collect', '--unit=' + unit,
                   '-p', 'MemoryAccounting=yes', '-p', f'MemoryMax={budget}G',
                   '-p', f'MemoryHigh={budget * 1024 - 512}M', '-p', 'MemorySwapMax=0',
                   '-p', 'TimeoutStopSec=12s', str(WORKSPACE / 'scripts/env.sh'), '/usr/bin/python3', '-B',
                   str(Path(__file__).resolve()), '--worker-root', str(root)]
        env = os.environ | {'LIDAR3D_ROS_DOMAIN_ID': DOMAIN, 'LIDAR3D_GAZEBO_MASTER_URI': MASTER}
        _store_json(root / 'scope_command.json', command)
        try:
            return subprocess.run(command, cwd=WORKSPACE, env=env, check=False).returncode
        finally:
            subprocess.run(['systemctl', '--user', 'stop', unit + '.scope'], stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL, check=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cohort', choices=SEED_BASE)
    parser.add_argument('--seed-base', type=int)
    parser.add_argument('--supplement-freeze', type=Path)
    parser.add_argument('--worker-root', type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.worker_root is not None:
        root = args.worker_root.resolve()
        if (root.parent != WORKSPACE / 'results/undulating_perception' or os.environ.get('ROS_DOMAIN_ID') != DOMAIN
                or os.environ.get('GAZEBO_MASTER_URI') != MASTER or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
            parser.error('worker requires the independent local run directory/domain/master')
        return _collect(root)
    if args.cohort is None:
        parser.error('--cohort is required')
    if (args.cohort == 'supplement_eval') != (args.supplement_freeze is not None):
        parser.error('--supplement-freeze is required for and only applies to supplement_eval')
    seed = args.seed_base if args.seed_base is not None else SEED_BASE[args.cohort]
    nominal = SEED_BASE[args.cohort]
    if not nominal <= seed < nominal + 1000:
        parser.error('seed base outside the disjoint cohort window')
    tag = args.cohort + '_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_' + uuid.uuid4().hex[:8]
    root = WORKSPACE / 'results/undulating_perception' / tag
    root.mkdir(parents=True)
    print('UNDULATING_RESULT ' + str(root), flush=True)
    config_path = (WORKSPACE / 'docs/evidence/undulating_road_20261130/patchwork_latency/candidate.yaml'
                   if args.cohort in WALL_COHORTS else CONFIG)
    config = config_path.read_text()
    if args.cohort != 'dev' and not yaml.safe_load(config).get('_freeze'):
        _store_json(root / 'RUN_STATUS.json', dict(complete=False, error='development configuration not frozen'))
        return 2
    sensor = yaml.safe_load((WORKSPACE / 'config/standard_lidar.yaml').read_text()) | {'scan_profile': 'focus_2_3m'}
    source = {str(path.relative_to(WORKSPACE)): hashlib.sha256(path.read_bytes()).hexdigest()
              for tree in ('src', 'external/adapters', 'scripts', 'config') for path in (WORKSPACE / tree).rglob('*')
              if path.is_file() and '__pycache__' not in path.parts}
    git = lambda *args: subprocess.check_output(['git', *args], cwd=WORKSPACE, env=os.environ | {'GIT_OPTIONAL_LOCKS': '0'}, text=True)
    manifest = dict(id=tag, cohort=args.cohort, cases=_cases(args.cohort, seed),
        sensor_config=sensor, mount=MOUNT.tolist(), domain=DOMAIN, master=MASTER, git_head=git('rev-parse', 'HEAD').strip(),
        git_status=git('status', '--short'), source_sha256=source, effective_config=config,
        config_sha256=hashlib.sha256(config.encode()).hexdigest())
    if args.supplement_freeze is not None:
        from evaluate_undulating_perception import check_supplement_holdout
        freeze_bytes = args.supplement_freeze.read_bytes()
        digest = hashlib.sha256(freeze_bytes).hexdigest()
        manifest['supplement_freeze_sha256'] = digest
        check_supplement_holdout(manifest, json.loads(freeze_bytes), digest)
        with (root / 'frozen_candidates.json').open('xb') as stream:
            stream.write(freeze_bytes)
    _store_json(root / 'manifest.json', manifest)
    try:
        status = _scope(root)
        if args.cohort == 'dev' and status == 0:
            from evaluate_undulating_perception import tune_development
            tune_development(root, CONFIG)
    except Exception as exc:
        _store_json(root / 'RUN_STATUS.json', dict(complete=False, error=repr(exc)))
        raise
    _store_json(root / 'RUN_STATUS.json', dict(complete=status == 0, returncode=status))
    return status


if __name__ == '__main__':
    raise SystemExit(main())
