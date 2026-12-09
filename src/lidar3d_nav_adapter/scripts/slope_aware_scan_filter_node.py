#!/usr/bin/python3
"""Filter only self and reliable road returns in the isolated navigation scan."""

import json
import time

import numpy as np
import rclpy
from lidar3d_interfaces.msg import RoadSurfaceGrid
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from lidar3d_nav_adapter.slope_scan_filter import SlopeScanFilter
from lidar3d_nav_adapter.terrain_cache import MappedStructures
from lidar3d_perception.geometry import transform_points


def _pose(message):
    translation, rotation = message.translation, message.rotation
    return (translation.x, translation.y, translation.z), (rotation.x, rotation.y, rotation.z, rotation.w)


class SlopeScan(Node):
    def __init__(self):
        super().__init__('slope_aware_scan_filter')
        footprint = self.declare_parameter('footprint_json', '[[0.32,0.24],[0.32,-0.24],[-0.32,-0.24],[-0.32,0.24]]')
        self.enabled = self.declare_parameter('enable_slope_filter', True).value
        self.aligned_odom_map = self.declare_parameter('guard_aligned_sim_odom', False).value
        self.core = SlopeScanFilter(json.loads(footprint.value))
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.map_frame = None
        self.pending_scan = self.pending_road = None
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(RoadSurfaceGrid, '/lidar3d/road_surface', self.on_road, 5)
        self.create_subscription(LaserScan, '/undulating_nav/scan_raw', self.on_scan, qos_profile_sensor_data)
        self.output = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.diagnostic = self.create_publisher(String, '/undulating_nav/scan_filter_stats', 10)
        self.create_timer(.02, self.process, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_map(self, message):
        info = message.info
        pos, quat = info.origin.position, info.origin.orientation
        yaw = np.arctan2(2*(quat.w*quat.z + quat.x*quat.y), 1-2*(quat.y**2 + quat.z**2))
        self.map_frame = message.header.frame_id
        self.core.update_static_map(MappedStructures(np.asarray(message.data).reshape(info.height, info.width),
                                                     info.resolution, (pos.x, pos.y), yaw))

    def on_road(self, message):
        if self.enabled and message.header.frame_id == 'base_footprint_3d':
            self.pending_road = message

    def on_scan(self, message):
        self.pending_scan = message, time.monotonic()

    def process(self):
        if self.pending_road is not None:
            road = self.pending_road
            stamp = Time.from_msg(road.header.stamp)
            try:
                pose = _pose(self.buffer.lookup_transform('odom', road.header.frame_id, stamp).transform)
            except TransformException:
                pass
            else:
                self.pending_road = None
                fields = [np.asarray(field).reshape(road.height, road.width)
                          for field in (road.elevation, road.slope, road.supported, road.hazard)]
                self.core.update_road_surface_arrays(road.origin_x, road.origin_y, road.resolution,
                                                     *fields, pose, stamp.nanoseconds)
        if self.pending_scan is None:
            return
        scan, received = self.pending_scan
        stamp = Time.from_msg(scan.header.stamp)
        scan_pose = world_pose = map_pose = None
        try:
            scan_pose = _pose(self.buffer.lookup_transform('base_footprint_3d', scan.header.frame_id, Time()).transform)
            if self.enabled and self.map_frame:
                world_pose = _pose(self.buffer.lookup_transform('odom', 'base_footprint_3d', stamp).transform)
                map_pose = _pose(self.buffer.lookup_transform(self.map_frame, 'odom', Time()).transform)
        except TransformException:
            if time.monotonic() - received < .15:
                return
        self.pending_scan = None
        stats = dict(self_removed=0, front_removed=0, rear_removed=0, wall_protected=0)
        stats['terrain_enabled'] = bool(self.enabled and world_pose and map_pose)
        if scan_pose is not None:
            values = np.asarray(scan.ranges)
            ids = np.flatnonzero(np.isfinite(values) & (values >= scan.range_min) & (values <= scan.range_max))
            angles = scan.angle_min + ids * scan.angle_increment
            endpoints = np.column_stack((values[ids] * np.cos(angles), values[ids] * np.sin(angles), np.zeros(len(ids))))
            points = transform_points(endpoints, *scan_pose)
            mask, counts = self.core.filter_points_in_base3d(points, world_pose, stamp.nanoseconds,
                                                            map_from_odom=map_pose, allow_terrain=stats['terrain_enabled'],
                                                            also_guard_aligned_odom=self.aligned_odom_map)
            for index in ids[mask]:
                scan.ranges[int(index)] = float('nan')
            stats.update(counts)
        self.output.publish(scan)
        self.diagnostic.publish(String(data=json.dumps(dict(scan_stamp_ns=stamp.nanoseconds, **stats))))


def main():
    rclpy.init()
    node = SlopeScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
