#!/usr/bin/python3
"""Run and audit one isolated, start-to-finish composite-road navigation trial."""

import argparse
from datetime import datetime, timezone
import gzip
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time
import uuid

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from lidar3d_interfaces.msg import DetectionArray
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavigationPath
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


WORKSPACE = Path(__file__).resolve().parents[1]
GOAL = (32.0, 0.0)


def _hull(points):
    points = np.asarray(points, dtype=float)
    return points[ConvexHull(points).vertices]


def _body_polygon(footprint, position, quaternion):
    footprint = np.asarray(footprint)
    vertices = np.vstack([np.column_stack((footprint, np.full(len(footprint), height))) for height in (0.0, .30)])
    return _hull((Rotation.from_quat(quaternion).apply(vertices) + position)[:, :2])


def _axes(polygon):
    edges = np.roll(polygon, 1, axis=0) - polygon
    normals = np.column_stack((-edges[:, 1], edges[:, 0]))
    return normals / np.linalg.norm(normals, axis=1)[:, None]


def _margin(body, hazard):
    axes = np.vstack((_axes(body), _axes(hazard)))
    first, second = body @ axes.T, hazard @ axes.T
    return float(np.max(np.maximum(second.min(axis=0) - first.max(axis=0), first.min(axis=0) - second.max(axis=0))))


def clearance(footprint, position, quaternion, hazard):
    return _margin(_body_polygon(footprint, position, quaternion), _hull(hazard))


def wall_echo_mask(endpoints, walls):
    points = np.asarray(endpoints)
    xx, yy, zz = points.T
    wall_hit = np.zeros(len(points), dtype=bool)
    for xmin, xmax, ymin, ymax in walls:
        wall_hit |= ((xmin - .03 <= xx) & (xx <= xmax + .03) &
                     (ymin - .03 <= yy) & (yy <= ymax + .03))
    return wall_hit & np.isfinite(points).all(axis=1) & (zz >= -.33) & (zz <= 1.43)


def wall_audit(marked, filtered):
    marked = np.asarray(marked, bool)
    return int(marked.sum()), int(np.count_nonzero(marked & ~np.isfinite(filtered)))


def lethal_centers(data, resolution, origin):
    rows, cols = np.nonzero(np.asarray(data) == 100)
    return np.asarray(origin) + (np.column_stack((cols, rows)) + .5) * resolution


def navigation_ready(has_scan, has_odometry, action_available, localized, states):
    return (has_scan and has_odometry and action_available and localized and
            all(states.get(name) == State.PRIMARY_STATE_ACTIVE for name in ('amcl', 'bt_navigator')))


def _stamp(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def _pose(transform):
    position, rotation = transform.translation, transform.rotation
    return [position.x, position.y, position.z], [rotation.x, rotation.y, rotation.z, rotation.w]


class Monitor(Node):
    def __init__(self):
        super().__init__('undulating_acceptance')
        self.odometry = []
        self.planar = []
        self.raw, self.filtered, self.stats = {}, {}, {}
        self.sources, self.inference = {}, {}
        self.commands, self.detections = [], []
        self.local_costmap, self.plans, self.risk_cloud = [], [], []
        self.scan_mount = None
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.states = {}
        self.state_queries = {}
        self.state_updated = {}
        self.lifecycle = {name: self.create_client(GetState, f'/{name}/get_state')
                          for name in ('amcl', 'bt_navigator')}
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Odometry, '/odom_3d', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_planar, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/undulating_nav/scan_raw', self.on_raw, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda msg: self.filtered.update({_stamp(msg): list(msg.ranges)}),
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/undulating_nav/scan_filter_stats', self.on_stats, 10)
        self.create_subscription(DiagnosticArray, '/lidar3d/sim_sensor_info', self.on_source,
                                 QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(DiagnosticArray, '/lidar3d/perception_status_three', self.on_inference, 10)
        self.create_subscription(DetectionArray, '/lidar3d/detections_three', self.on_detection, 5)
        self.create_subscription(Twist, '/undulating_nav/cmd_vel', self.on_command, 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.on_local_costmap, 5)
        self.create_subscription(NavigationPath, '/plan', self.on_plan, 5)
        self.create_subscription(PointCloud2, '/undulating_nav/risk_cloud', self.on_risk_cloud, 5)

    def ready(self):
        now = time.monotonic()
        for name, service in self.lifecycle.items():
            pending = self.state_queries.get(name)
            if pending is not None and pending.done():
                response = pending.result()
                if response is not None:
                    self.states[name] = response.current_state.id
                del self.state_queries[name]
            if name not in self.state_queries and now - self.state_updated.get(name, 0.0) >= .3:
                if service.service_is_ready():
                    self.state_queries[name] = service.call_async(GetState.Request())
                    self.state_updated[name] = now
        localized = self.buffer.can_transform('map', 'base_footprint', Time())
        return navigation_ready(bool(self.filtered), bool(self.odometry), self.navigator.server_is_ready(),
                                localized, self.states)

    def on_pose(self, message):
        pose, twist = message.pose.pose, message.twist.twist
        pos, quat = pose.position, pose.orientation
        self.odometry.append(dict(stamp=_stamp(message), wall=time.monotonic(), xyz=[pos.x, pos.y, pos.z],
                                  rotation=[quat.x, quat.y, quat.z, quat.w],
                                  linear=[twist.linear.x, twist.linear.y, twist.linear.z], omega=twist.angular.z))

    def on_planar(self, message):
        pose = message.pose.pose
        self.planar.append([_stamp(message), pose.position.z, pose.orientation.x, pose.orientation.y])

    def on_raw(self, message):
        self.raw[_stamp(message)] = (message.angle_min, message.angle_increment, list(message.ranges))
        if self.scan_mount is None:
            try:
                self.scan_mount = _pose(self.buffer.lookup_transform('base_footprint_3d', message.header.frame_id,
                                                                       Time()).transform)
            except TransformException:
                pass

    def on_stats(self, message):
        data = json.loads(message.data)
        self.stats[data['scan_stamp_ns']] = data

    def on_source(self, message):
        if message.status:
            values = {item.key: item.value for item in message.status[0].values}
            if 'pointcloud_publish_steady_ns' in values:
                self.sources[_stamp(message)] = values

    def on_inference(self, message):
        if message.status:
            self.inference[_stamp(message)] = {item.key: item.value for item in message.status[0].values}

    def on_detection(self, message):
        records = [[item.classification, item.bbox_pose.position.x, item.bbox_pose.position.y,
                    item.bbox_size.x, item.bbox_size.y, item.observed_height, item.observed_depth,
                    item.depth_valid] for item in message.detections]
        self.detections.append([_stamp(message), message.reference_reliable, message.frames_used, records])

    def on_command(self, message):
        self.commands.append([time.monotonic(), message.linear.x, message.angular.z])

    def on_local_costmap(self, message):
        stamp = _stamp(message)
        if self.local_costmap and stamp - self.local_costmap[-1][0] < 350_000_000:
            return
        info = message.info
        matrix = np.asarray(message.data).reshape(info.height, info.width)
        origin = (info.origin.position.x, info.origin.position.y)
        self.local_costmap.append([stamp, message.header.frame_id, lethal_centers(matrix, info.resolution, origin).tolist()])

    def on_plan(self, message):
        self.plans.append([_stamp(message), message.header.frame_id,
                           [[pose.pose.position.x, pose.pose.position.y] for pose in message.poses]])

    def on_risk_cloud(self, message):
        stamp = _stamp(message)
        if self.risk_cloud and stamp - self.risk_cloud[-1][0] < 250_000_000:
            return
        points = read_points_numpy(message, field_names=('x', 'y', 'z'), skip_nans=True)
        self.risk_cloud.append([stamp, message.header.frame_id, points.tolist()])

    def summary(self, actual, since):
        truth = json.loads((actual/'truth.json').read_text())
        footprint = json.loads((actual/'trial.json').read_text())['footprint']
        posed = [row for row in self.odometry if row['wall'] >= since]
        if not posed:
            return {}
        end = posed[-1]
        footprints = [_body_polygon(footprint, row['xyz'], row['rotation']) for row in posed]
        hazards = {target['id']: _hull(target['footprint']) for target in truth['truth']}
        margins = {key: min(_margin(body, polygon) for body in footprints) for key, polygon in hazards.items()}
        wall_frames, checked, removed = self.audit_scans(truth['walls'])
        sources = [(int(self.sources[key]['pointcloud_publish_steady_ns']), value) for key, value in self.inference.items()
                   if key in self.sources and not value['error'] and
                   int(self.sources[key]['pointcloud_publish_steady_ns']) > 0]
        samples = [(float(value['alarm_publish_monotonic']) * 1e9 - sent)/1e6 for sent, value in sources]
        start = posed[0]
        valid_stamps = [float(value['alarm_publish_monotonic']) for value in self.inference.values()
                        if not value['error'] and value['reference_reliable'] == 'True']
        output_rate = (len(valid_stamps)-1)/(max(valid_stamps)-min(valid_stamps)) if len(valid_stamps) > 1 else None
        return dict(end_xyz=end['xyz'], endpoint_error_m=math.dist(end['xyz'][:2], GOAL), stop_speed_m_s=float(np.linalg.norm(end['linear'])),
                    stop_angular_rad_s=abs(end['omega']), maximum_x_m=max(row['xyz'][0] for row in posed),
                    minimum_horizontal_margin_m=margins, overlap_ids=[key for key, margin in margins.items() if margin <= 0],
                    audit_scan_frames=wall_frames, wall_beams_checked=checked, wall_beams_removed=removed,
                    filter_counts={field: sum(row[field] for row in self.stats.values()) for field in
                                   ('self_removed', 'front_removed', 'rear_removed', 'wall_protected')},
                    planar_odometry_flat=bool(self.planar) and all(flat == [0., 0., 0.] for _, *flat in self.planar),
                    rtf=(end['stamp']-start['stamp'])*1e-9/max(.001, end['wall']-start['wall']),
                    reliable_output_hz=output_rate, latency_pairs=len(samples),
                    online_e2e_p50_p95_p99_ms=np.percentile(samples,[50,95,99]).tolist() if samples else None)

    def audit_scans(self, walls):
        if self.scan_mount is None or not self.odometry:
            return 0, 0, 0
        stamps = np.array([row['stamp'] for row in self.odometry])
        frames = checked = removed = 0
        position, orientation = self.scan_mount
        mounting = Rotation.from_quat(orientation)
        for stamp in sorted(self.raw.keys() & self.filtered.keys()):
            nearest = min(np.clip(np.searchsorted(stamps, stamp) + np.array([-1, 0]), 0, len(stamps)-1),
                          key=lambda index: abs(stamps[index]-stamp))
            if abs(stamps[nearest] - stamp) > 35_000_000:
                continue
            angle, increment, ranges = self.raw[stamp]
            ranges = np.asarray(ranges)
            bearing = angle + increment * np.arange(len(ranges))
            safe = np.where(np.isfinite(ranges), ranges, 0.0)
            local = mounting.apply(np.column_stack((safe*np.cos(bearing), safe*np.sin(bearing), np.zeros(len(safe)))))
            body = self.odometry[nearest]
            world = Rotation.from_quat(body['rotation']).apply(local + position) + body['xyz']
            marked = wall_echo_mask(world, walls) & np.isfinite(ranges)
            found, missing = wall_audit(marked, self.filtered[stamp])
            frames += 1
            checked += found
            removed += missing
        return frames, checked, removed

    def export(self, path):
        data = dict(odometry=self.odometry, planar=self.planar, scan_mount=self.scan_mount, raw=self.raw,
                    filtered=self.filtered, scan_filter_stats=self.stats, diagnostics=self.inference,
                    native_source=self.sources, detections=self.detections, commands=self.commands,
                    local_costmap=self.local_costmap, plans=self.plans, risk_cloud=self.risk_cloud)
        with gzip.open(path, 'xt') as stream:
            json.dump(data, stream)


def _run_dir(log):
    seen = re.search(r'^UNDULATING_NAV_RUN (.+)$', log, re.MULTILINE)
    return Path(seen.group(1)) if seen else None


def _memory_peak(log):
    seen = re.search(r'^UNDULATING_NAV_SCOPE (\S+)', log, re.MULTILINE)
    if not seen:
        return None
    query = subprocess.run(['systemctl', '--user', 'show', '-p', 'ControlGroup', '--value', seen.group(1)],
                           capture_output=True, text=True, check=False)
    if query.returncode or not query.stdout.strip():
        return None
    try:
        return int((Path('/sys/fs/cgroup') / query.stdout.strip().lstrip('/') / 'memory.peak').read_text())
    except (OSError, ValueError):
        return None


def run(args):
    ident = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_' + uuid.uuid4().hex[:8]
    output = WORKSPACE / 'results/undulating_nav_checks' / ident
    output.mkdir(parents=True)
    print('UNDULATING_NAV_CHECK', output, flush=True)
    command = [str(WORKSPACE/'scripts/run_undulating_nav.sh'), 'view:=none', 'hazards_enabled:=true',
               'performance_profile:=' + args.performance, 'surface_backend:=' + args.surface_backend,
               'enable_slope_filter:=' + args.enable_slope_filter,
               'wall_ray_evidence:=' + ('true' if args.wall_ray_evidence else 'false')]
    status = dict(label=args.label, command=command)
    env = os.environ | {'LIDAR3D_ROS_DOMAIN_ID': '87', 'LIDAR3D_GAZEBO_MASTER_URI': 'http://127.0.0.1:22655'}
    log_path = output / 'launch.log'
    action_started = time.monotonic()
    actual = None
    with log_path.open('x') as log:
        launch = subprocess.Popen(command, cwd=WORKSPACE, stdout=log, stderr=subprocess.STDOUT, env=env)
        rclpy.init()
        observer = Monitor()

        def spin_until(predicate, timeout):
            limit = time.monotonic() + timeout
            while launch.poll() is None and time.monotonic() < limit and not predicate():
                rclpy.spin_once(observer, timeout_sec=.04)
            return predicate()

        try:
            def ready():
                return observer.ready() and (not args.wall_ray_evidence or any(
                    value.get('wall_ray_evidence_active') == 'True' for value in observer.inference.values()))

            if not spin_until(ready, 75.0):
                raise RuntimeError(f'Nav2 lifecycle or localization not ready: {observer.states}')
            request = NavigateToPose.Goal()
            request.pose.header.frame_id = 'map'
            request.pose.pose.position.x, request.pose.pose.position.y = GOAL
            request.pose.pose.orientation.w = 1.0
            action_started = time.monotonic()
            goal = observer.navigator.send_goal_async(request)
            if not spin_until(goal.done, 8.0) or not goal.result().accepted:
                raise RuntimeError('Nav2 did not accept the goal')
            handle = goal.result()
            result = handle.get_result_async()
            best, last_progress = 0.0, time.monotonic()
            until = time.monotonic() + args.goal_timeout
            while launch.poll() is None and time.monotonic() < until and not result.done():
                rclpy.spin_once(observer, timeout_sec=.04)
                now = time.monotonic()
                if observer.odometry and observer.odometry[-1]['xyz'][0] > best + .10:
                    best, last_progress = observer.odometry[-1]['xyz'][0], now
                if now - last_progress > 60.0:
                    break
            if result.done():
                status['navigation_status'] = result.result().status
            else:
                status['failure'] = 'no progress for 60 s or overall goal deadline'
                canceled = handle.cancel_goal_async()
                spin_until(canceled.done, 4.0)
            spin_until(lambda: False, 4.0)
        except RuntimeError as exc:
            status['failure'] = str(exc)
        finally:
            snapshot = log_path.read_text()
            actual = _run_dir(snapshot)
            status['memory_peak_bytes'] = _memory_peak(snapshot)
            stopped_at = time.monotonic()
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
            try:
                status['launch_returncode'] = launch.wait(timeout=20.0)
            except subprocess.TimeoutExpired:
                status['shutdown_timeout'] = True
                status['launch_returncode'] = None
            status['shutdown_seconds'] = time.monotonic() - stopped_at
            observer.destroy_node()
            rclpy.try_shutdown()
    finished = log_path.read_text()
    status['shutdown_timeout'] = status.get('shutdown_timeout', False) or bool(re.search(r'gzserver.*SIGKILL', finished))
    status['gazebo_exit'] = next((line for line in reversed(finished.splitlines()) if
                                  '[gzserver-' in line and ('has finished' in line or 'process has died' in line)), None)
    status['run_directory'] = str(actual) if actual is not None else None
    if actual is not None:
        status.update(observer.summary(actual, action_started))
    if args.wall_ray_evidence:
        status['wall_evidence_frames'] = sum(value.get('wall_ray_evidence_active') == 'True'
                                             for value in observer.inference.values())
        status['perception_frames'] = len(observer.inference)
    status['passed'] = (status.get('navigation_status') == GoalStatus.STATUS_SUCCEEDED and
                        status.get('endpoint_error_m', math.inf) <= .42 and status.get('stop_speed_m_s', math.inf) < .03
                        and status.get('stop_angular_rad_s', math.inf) < .08 and not status.get('overlap_ids', ['unobserved'])
                        and status.get('wall_beams_checked', 0) > 0 and status.get('wall_beams_removed') == 0
                        and status.get('planar_odometry_flat') and not status['shutdown_timeout'])
    observer.export(output/'trace.json.gz')
    (output/'summary.json').write_text(json.dumps(status, indent=2))
    if actual is not None:
        for artifact in ('trace.json.gz', 'summary.json', 'launch.log'):
            shutil.copyfile(output/artifact, actual/artifact)
    print(json.dumps(status), flush=True)
    return 0 if status['passed'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', required=True)
    parser.add_argument('--surface-backend', choices=('patchworkpp_local', 'baseline_planar'), required=True)
    parser.add_argument('--enable-slope-filter', choices=('true', 'false'), required=True)
    parser.add_argument('--performance', choices=('desktop', 'fast'), default='desktop')
    parser.add_argument('--goal-timeout', type=float, default=350.)
    parser.add_argument('--wall-ray-evidence', action='store_true')
    args = parser.parse_args()
    if args.wall_ray_evidence and args.surface_backend != 'patchworkpp_local':
        parser.error('wall-ray evidence requires the local Patchwork++ backend')
    if (os.environ.get('ROS_DOMAIN_ID'), os.environ.get('GAZEBO_MASTER_URI'), os.environ.get('ROS_LOCALHOST_ONLY')) != (
            '87', 'http://127.0.0.1:22655', '1'):
        parser.error('use the isolated validation domain and port')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
