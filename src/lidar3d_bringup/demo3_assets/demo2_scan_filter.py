#!/usr/bin/env python3
"""视频二仿真激光自身回波过滤：/scan -> /scan_demo2。

实测 CPU ray 在车体运动时出现轮廓内部回波，原始数据仍保留在
/scan。仅把终点在原 Nav2 footprint 内的光束标为 NaN；不把它改成
无障碍的最大量程。本机 Karto::OccupancyGrid::AddScan 会跳过 NaN，
既不标障碍，也不沿该光束清出自由空间。原 SLAM/Smac/RPP 保持原参数。
"""
import argparse
import copy
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml


def inside_polygon(x, y, points):
    """二维射线法；轮廓几何直接读取原配置，不添加外部膨胀半径。"""
    inside = False
    for a, b in zip(points, points[1:] + points[:1]):
        if (a[1] > y) != (b[1] > y):
            crossing_x = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if x < crossing_x:
                inside = not inside
    return inside


class ScanFilter(Node):
    def __init__(self, params):
        super().__init__('demo2_scan_filter')
        data = yaml.safe_load(Path(params).read_text(encoding='utf-8'))
        self.footprint = json.loads(data['local_costmap']['local_costmap']['ros__parameters']['footprint'])
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(LaserScan, '/scan_demo2', qos_profile_sensor_data)
        self.stats_pub = self.create_publisher(String, '/demo2/scan_filter_stats', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.frames = 0
        self.masked = 0
        self.last_log = 0.0

    def on_scan(self, scan):
        try:
            # 固定外参从原模型 TF 读取；不假定激光一定在车体坐标原点。
            t = self.buffer.lookup_transform('base_footprint', scan.header.frame_id, Time())
        except Exception:
            return  # 外参未就绪时不发布猜测的过滤结果。
        p, q = t.transform.translation, t.transform.rotation
        r00, r01 = 1-2*(q.y*q.y+q.z*q.z), 2*(q.x*q.y-q.z*q.w)
        r10, r11 = 2*(q.x*q.y+q.z*q.w), 1-2*(q.x*q.x+q.z*q.z)
        filtered = copy.deepcopy(scan)
        count = 0
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
                continue
            angle = scan.angle_min + i*scan.angle_increment
            a, b = distance*math.cos(angle), distance*math.sin(angle)
            x, y = p.x+r00*a+r01*b, p.y+r10*a+r11*b
            if inside_polygon(x, y, self.footprint):
                filtered.ranges[i] = math.nan
                count += 1
        self.frames += 1
        self.masked += count
        self.pub.publish(filtered)  # frame、时间戳、所有轮廓外量程均不修改。
        stats = {'frames': self.frames, 'masked_beams': self.masked,
                 'last_frame_masked': count, 'scan_stamp': scan.header.stamp.sec+scan.header.stamp.nanosec*1e-9}
        self.stats_pub.publish(String(data=json.dumps(stats)))
        if count and time.monotonic()-self.last_log > 5:
            self.get_logger().info(f'SELF_RETURN_FILTER 本帧轮廓内回波={count} 累计={self.masked}')
            self.last_log = time.monotonic()


def main():
    from rclpy.utilities import remove_ros_args
    parser = argparse.ArgumentParser()
    parser.add_argument('--nav-params', required=True)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    rclpy.init(args=sys.argv)
    node = ScanFilter(args.nav_params)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
