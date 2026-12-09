#!/usr/bin/python3
"""Mark detected hazards in the isolated Nav2 costmaps."""
from collections import deque
import math

from lidar3d_interfaces.msg import Detection, DetectionArray
from nav_msgs.msg import OccupancyGrid
import numpy as np
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from lidar3d_nav_adapter.terrain_cache import (
    MappedStructures, TerrainCache, build_local_mark_points, stone_mark_has_height_evidence,
)
from lidar3d_perception.geometry import transform_points


class RiskCloud(Node):
    def __init__(self):
        super().__init__('risk_cloud')
        self.pub = self.create_publisher(PointCloud2, 'risk_cloud', 5)
        self.frame = self.declare_parameter('target_frame', 'lidar3d/base').value
        self.padding = self.declare_parameter('terrain_padding_m', 0.).value
        self.use_detection_z = self.declare_parameter('use_detection_z', False).value
        self.max_horizontal = self.declare_parameter('max_horizontal_extent_m', 3.).value
        self.max_stone_height = self.declare_parameter('max_stone_height_m', 1.).value
        self.min_mark_height = self.declare_parameter('min_stone_mark_height_m', 0.).value
        self.immediate_stone_height = self.declare_parameter('immediate_stone_height_m', 0.).value
        self.confirm_fused_negative = self.declare_parameter('confirm_fused_negative', False).value
        self.require_measured_height = self.declare_parameter('require_stone_height', False).value
        self.fixed_frame = self.declare_parameter('terrain_fixed_frame', '').value
        self.static_map_topic = self.declare_parameter('static_structure_map_topic', '').value
        self.aligned_wall_risk = self.declare_parameter('deduplicate_aligned_sim_walls', False).value
        self.structures = None
        if self.fixed_frame:
            retention=self.declare_parameter('terrain_retention_s', 60.).value
            self.cache=TerrainCache(retention)
            self.pending=deque(maxlen=20)
            self.buffer=Buffer(node=self)
            self.listener=TransformListener(self.buffer,self)
            self.create_timer(.10,self.republish)
        if self.static_map_topic and self.fixed_frame:
            qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid,self.static_map_topic,self.update_structures,qos)
        inputs = self.declare_parameter('input_topics', ['/lidar3d/detections_three']).value
        for topic in inputs:
            self.create_subscription(DetectionArray, topic, self.mark, 5)

    def update_structures(self, msg):
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.structures = MappedStructures(np.asarray(msg.data).reshape(info.height,info.width),
                                           info.resolution,(p.x,p.y),yaw)
        self.structure_frame = msg.header.frame_id

    def mark(self, msg):
        if msg.header.frame_id != self.frame or not msg.reference_reliable:
            return
        marks = []
        for detection in msg.detections:
            if detection.classification not in (Detection.STONE, Detection.POTHOLE,
                                                  Detection.SUSPECTED_NEGATIVE):
                continue
            center, size = detection.bbox_pose.position, detection.bbox_size
            if not all(map(math.isfinite, (center.x, center.y, size.x, size.y))):
                continue
            if not (0 <= size.x <= self.max_horizontal and 0 <= size.y <= min(1.6,self.max_horizontal)):
                continue
            if detection.classification == Detection.STONE and (
                    (self.require_measured_height and not detection.height_valid) or
                    not math.isfinite(detection.observed_height) or
                    not stone_mark_has_height_evidence(detection.observed_height, detection.height_valid,
                                                       self.min_mark_height) or
                    detection.observed_height > self.max_stone_height):
                continue
            points = build_local_mark_points((center.x, center.y, center.z), (size.x, size.y),
                                             self.padding, self.use_detection_z)
            if not points:
                continue
            weak_stone = (detection.classification == Detection.STONE and
                          detection.observed_height < self.immediate_stone_height)
            fused_suspect = (self.confirm_fused_negative and msg.mode == DetectionArray.THREE_FRAME and
                             detection.classification == Detection.SUSPECTED_NEGATIVE)
            group = detection.classification if self.fixed_frame and (weak_stone or fused_suspect) else None
            outline = None
            if self.static_map_topic and (detection.classification == Detection.STONE or self.aligned_wall_risk):
                outline_z = center.z if self.use_detection_z else 0.
                outline = [(center.x,center.y,outline_z)] + [
                    (center.x+dx*size.x/2,center.y+dy*size.y/2,outline_z)
                    for dx,dy in ((-1,-1),(-1,1),(1,-1),(1,1))]
            marks.append((group,points,outline))
        if not self.fixed_frame:
            self.pub.publish(create_cloud_xyz32(msg.header, [p for _,points,_ in marks for p in points]))
        elif marks:
            self.pending.append((msg.header,marks))

    def remove_wall_duplicates(self, marks, stamp, fixed_pose):
        if self.structures is None or not any(outline is not None for _,_,outline in marks):
            return marks
        if self.aligned_wall_risk:
            kept = []
            sensor_xy = fixed_pose[0][:2]
            for group, points, outline in marks:
                if outline is not None:
                    projected = transform_points(outline, *fixed_pose)[:, :2]
                    policy = self.structures.aligned_risk_policy(projected)
                    if policy == 'duplicate':
                        self.get_logger().info(f'UNDULATING_WALL_DUPLICATE x={projected[0,0]:.3f} y={projected[0,1]:.3f}',
                                               throttle_duration_sec=.5)
                        continue
                    if policy == 'unpadded':
                        extent = np.ptp(np.asarray(outline)[:, :2], axis=0)
                        points = build_local_mark_points(outline[0], extent, 0., self.use_detection_z)
                if points:
                    world_xy = transform_points(points, *fixed_pose)[:, :2]
                    visible = self.structures.visible_free_mask(world_xy, sensor_xy)
                    points = [pt for pt, ok in zip(points, visible) if ok]
                if not points:
                    continue
                kept.append((group, points, outline))
            return kept
        try:
            pose = self.buffer.lookup_transform(self.structure_frame,self.frame,stamp).transform
        except TransformException:
            return marks
        p, q = pose.translation, pose.rotation
        kept = []
        for group, points, outline in marks:
            if outline is not None:
                xy = transform_points(outline,(p.x,p.y,p.z),(q.x,q.y,q.z,q.w))[:,:2]
                if self.structures.contains_return(xy[0],xy[1:]):
                    self.get_logger().info(f'DEMO3_STATIC_RETURN x={xy[0,0]:.3f} y={xy[0,1]:.3f}',
                                           throttle_duration_sec=.5)
                    continue
            kept.append((group,points,outline))
        return kept

    def republish(self):
        now = self.get_clock().now().nanoseconds
        points = self.cache.points(now)
        fresh = deque(maxlen=self.pending.maxlen)
        for header, marks in self.pending:
            stamp = Time.from_msg(header.stamp)
            age=now-stamp.nanoseconds
            if -150_000_000 <= age < 0:
                fresh.append((header,marks))
                continue
            if not 0 <= age <= 500_000_000:
                continue
            try:
                pose = self.buffer.lookup_transform(self.fixed_frame,self.frame,stamp).transform
            except TransformException:
                fresh.append((header,marks))
                continue
            p,q=pose.translation,pose.rotation
            translation, rotation = (p.x,p.y,p.z), (q.x,q.y,q.z,q.w)
            marked = {}
            for group, observed, _ in self.remove_wall_duplicates(marks,stamp,(translation,rotation)):
                marked.setdefault(group,[]).extend(observed)
            for group, observed in marked.items():
                self.cache.remember(observed,translation,rotation,stamp.nanoseconds,confirmation_group=group)
        self.pending=fresh
        if points or self.cache.cells:
            try:
                pose=self.buffer.lookup_transform(self.fixed_frame,self.frame,Time())
            except TransformException:
                return
            header=Header(frame_id=self.fixed_frame,stamp=pose.header.stamp)
            self.pub.publish(create_cloud_xyz32(header,self.cache.points(now)))


def main():
    rclpy.init()
    node = RiskCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
