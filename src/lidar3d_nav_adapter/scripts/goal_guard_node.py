#!/usr/bin/env python3
"""Reject invalid manual goals upfront and cancel active goals if newly blocked."""

import json
import math

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from lidar3d_nav_adapter.goal_guard import (
    CostmapView,
    GoalCheckResult,
    reason_display_text,
    reason_zh,
    yaw_from_quaternion,
)


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _rotate_xy(x, y, q):
    qx, qy, qz, qw = q
    yaw = yaw_from_quaternion(qx, qy, qz, qw)
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


class GoalGuardNode(Node):
    def __init__(self):
        super().__init__('goal_guard')
        self.declare_parameter('request_topic', '/undulating_nav/goal_pose_request')
        self.declare_parameter('accepted_goal_topic', '/undulating_nav/accepted_goal_pose')
        self.declare_parameter('costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('fallback_map_topic', '/map')
        self.declare_parameter('action_name', '/navigate_to_pose')
        self.declare_parameter('status_topic', '/undulating_nav/goal_guard_status')
        self.declare_parameter('marker_topic', '/undulating_nav/goal_guard_markers')
        self.declare_parameter('footprint_json', '[[0.32, 0.24], [0.32, -0.24], [-0.32, -0.24], [-0.32, 0.24]]')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('alert_duration_s', 4.0)

        self.footprint = json.loads(self.get_parameter('footprint_json').value)
        self.robot_frame = self.get_parameter('robot_frame').value
        self.alert_duration_s = float(self.get_parameter('alert_duration_s').value)

        self.costmap_view = None
        self.costmap_frame = 'map'
        self.has_global_costmap = False
        self.request_seq = 0
        self.active_goal = None  # dict(seq, x, y, yaw, frame_id)
        self.active_goal_handle = None
        self.cancel_pending_seq = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, self.get_parameter('costmap_topic').value, self.on_costmap, latched
        )
        self.create_subscription(
            OccupancyGrid, self.get_parameter('fallback_map_topic').value, self.on_fallback_map, latched
        )
        self.create_subscription(
            PoseStamped, self.get_parameter('request_topic').value, self.on_goal_request, 10
        )

        self.accepted_pub = self.create_publisher(
            PoseStamped, self.get_parameter('accepted_goal_topic').value, 10
        )
        self.status_pub = self.create_publisher(
            String, self.get_parameter('status_topic').value, 10
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, self.get_parameter('marker_topic').value, 5
        )
        self.nav_client = ActionClient(self, NavigateToPose, self.get_parameter('action_name').value)

    def _parse_grid(self, msg):
        width, height = int(msg.info.width), int(msg.info.height)
        if width <= 0 or height <= 0 or len(msg.data) != width * height:
            return None
        arr = np.asarray(msg.data, dtype=np.int16).reshape((height, width))
        ori = msg.info.origin.orientation
        yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        origin = (float(msg.info.origin.position.x), float(msg.info.origin.position.y))
        return CostmapView(arr, float(msg.info.resolution), origin, yaw)

    def on_fallback_map(self, msg):
        if self.has_global_costmap:
            return
        view = self._parse_grid(msg)
        if view is not None:
            self.costmap_view = view
            self.costmap_frame = msg.header.frame_id or 'map'

    def on_costmap(self, msg):
        view = self._parse_grid(msg)
        if view is None:
            return
        self.has_global_costmap = True
        self.costmap_view = view
        self.costmap_frame = msg.header.frame_id or 'map'
        self._monitor_active_goal()

    def lookup_robot_xy(self, target_frame):
        try:
            tf = self.tf_buffer.lookup_transform(target_frame, self.robot_frame, rclpy.time.Time())
        except TransformException:
            return None
        return float(tf.transform.translation.x), float(tf.transform.translation.y)

    def _pose_in_costmap_frame(self, msg):
        source_frame = msg.header.frame_id or self.costmap_frame
        if source_frame == self.costmap_frame:
            q = msg.pose.orientation
            return (
                float(msg.pose.position.x),
                float(msg.pose.position.y),
                yaw_from_quaternion(q.x, q.y, q.z, q.w),
                msg,
            )
        try:
            tf = self.tf_buffer.lookup_transform(self.costmap_frame, source_frame, rclpy.time.Time())
        except TransformException:
            return None
        tq = tf.transform.rotation
        q_tf = (tq.x, tq.y, tq.z, tq.w)
        rx, ry = _rotate_xy(float(msg.pose.position.x), float(msg.pose.position.y), q_tf)
        nx = float(tf.transform.translation.x) + rx
        ny = float(tf.transform.translation.y) + ry
        pq = msg.pose.orientation
        nq = _quat_mul(q_tf, (pq.x, pq.y, pq.z, pq.w))
        transformed = PoseStamped()
        transformed.header.stamp = msg.header.stamp
        transformed.header.frame_id = self.costmap_frame
        transformed.pose.position.x = nx
        transformed.pose.position.y = ny
        transformed.pose.position.z = float(msg.pose.position.z)
        transformed.pose.orientation.x = nq[0]
        transformed.pose.orientation.y = nq[1]
        transformed.pose.orientation.z = nq[2]
        transformed.pose.orientation.w = nq[3]
        return nx, ny, yaw_from_quaternion(*nq), transformed

    def send_nav_goal(self, pose_msg):
        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            return None
        goal = NavigateToPose.Goal()
        goal.pose = pose_msg
        return self.nav_client.send_goal_async(goal)

    def _publish_status(self, status, phase, result, goal_xyyaw, message):
        payload = {
            'status': status,
            'phase': phase,
            'reason': result.reason,
            'cost': result.cost,
            'goal': [round(float(v), 4) for v in goal_xyyaw],
            'message': message,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(msg)

    def _clear_markers(self):
        clear = Marker()
        clear.header.frame_id = self.costmap_frame
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.ns = 'goal_guard'
        clear.action = Marker.DELETEALL
        arr = MarkerArray()
        arr.markers = [clear]
        self.marker_pub.publish(arr)

    def _publish_invalid_markers(self, x, y, reason):
        stamp = self.get_clock().now().to_msg()
        secs = int(self.alert_duration_s)
        nsecs = int(round((self.alert_duration_s - secs) * 1e9))
        lifetime = Duration(sec=secs, nanosec=nsecs)

        # 1) Bold red X centered at rejected goal
        cross = Marker()
        cross.header.frame_id = self.costmap_frame
        cross.header.stamp = stamp
        cross.ns = 'goal_guard'
        cross.id = 1
        cross.type = Marker.LINE_LIST
        cross.action = Marker.ADD
        cross.scale.x = 0.12
        cross.color.r, cross.color.g, cross.color.b, cross.color.a = 1.0, 0.12, 0.12, 1.0
        cross.lifetime = lifetime
        span = 0.42
        label_y = 3.2 if y >= 0.0 else -3.2
        cross.points = [
            Point(x=x - span, y=y - span, z=0.28),
            Point(x=x + span, y=y + span, z=0.28),
            Point(x=x - span, y=y + span, z=0.28),
            Point(x=x + span, y=y - span, z=0.28),
            # Leader line from the rejected spot to the high-contrast banner outside the corridor
            Point(x=x, y=y, z=0.28),
            Point(x=x, y=label_y * 0.78, z=0.45),
        ]

        # 2) Bright red ring around rejected goal
        ring = Marker()
        ring.header.frame_id = self.costmap_frame
        ring.header.stamp = stamp
        ring.ns = 'goal_guard'
        ring.id = 2
        ring.type = Marker.LINE_STRIP
        ring.action = Marker.ADD
        ring.scale.x = 0.10
        ring.color.r, ring.color.g, ring.color.b, ring.color.a = 1.0, 0.25, 0.10, 1.0
        ring.lifetime = lifetime
        radius = 0.50
        ring.points = [
            Point(
                x=x + radius * math.cos(2.0 * math.pi * k / 24),
                y=y + radius * math.sin(2.0 * math.pi * k / 24),
                z=0.25,
            )
            for k in range(25)
        ]

        # 3) Large high-contrast ASCII banner placed over the dark RViz background
        label = Marker()
        label.header.frame_id = self.costmap_frame
        label.header.stamp = stamp
        label.ns = 'goal_guard'
        label.id = 3
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = min(max(x, 3.0), 31.0)
        label.pose.position.y = label_y
        label.pose.position.z = 0.65
        label.pose.orientation.w = 1.0
        label.scale.z = 0.85
        label.color.r, label.color.g, label.color.b, label.color.a = 1.0, 0.30, 0.22, 1.0
        label.text = reason_display_text(reason)
        label.lifetime = lifetime

        arr = MarkerArray()
        arr.markers = [cross, ring, label]
        self.marker_pub.publish(arr)

    def on_goal_request(self, msg):
        if self.costmap_view is None:
            res = GoalCheckResult(False, 'no_costmap', None)
            x, y = float(msg.pose.position.x), float(msg.pose.position.y)
            self._publish_invalid_markers(x, y, res.reason)
            self._publish_status('rejected', 'precheck', res, (x, y, 0.0), f'目标无效（{reason_zh(res.reason)}），已拒绝')
            self.get_logger().warn(f'目标无效（{reason_zh(res.reason)}），已拒绝: ({x:.2f}, {y:.2f})')
            return

        converted = self._pose_in_costmap_frame(msg)
        if converted is None:
            res = GoalCheckResult(False, 'tf_unavailable', None)
            x, y = float(msg.pose.position.x), float(msg.pose.position.y)
            self._publish_invalid_markers(x, y, res.reason)
            self._publish_status('rejected', 'precheck', res, (x, y, 0.0), f'目标无效（{reason_zh(res.reason)}），已拒绝')
            self.get_logger().warn(f'目标无效（{reason_zh(res.reason)}），已拒绝')
            return

        x, y, yaw, goal_msg = converted
        robot_xy = self.lookup_robot_xy(self.costmap_frame)
        res = self.costmap_view.evaluate_goal(
            x, y, yaw, self.footprint, robot_xy=robot_xy, check_connectivity=True
        )
        if not res.valid:
            self._publish_invalid_markers(x, y, res.reason)
            detail = f'目标无效（{reason_zh(res.reason)}），已拒绝'
            self._publish_status('rejected', 'precheck', res, (x, y, yaw), detail)
            self.get_logger().warn(f'{detail}: ({x:.2f}, {y:.2f}), cost={res.cost}')
            return

        self.request_seq += 1
        seq = self.request_seq
        self.cancel_pending_seq = None
        self.active_goal = {'seq': seq, 'x': x, 'y': y, 'yaw': yaw, 'frame_id': self.costmap_frame}
        self.active_goal_handle = None
        self._clear_markers()
        self.accepted_pub.publish(goal_msg)
        future = self.send_nav_goal(goal_msg)
        if future is None:
            self.active_goal = None
            fail = GoalCheckResult(False, 'nav_unavailable', res.cost)
            self._publish_status('rejected', 'precheck', fail, (x, y, yaw), '导航服务未就绪，请稍后重试')
            self.get_logger().warn('NavigateToPose 服务未就绪，无法发送目标')
            return
        future.add_done_callback(lambda fut, s=seq: self._on_goal_response(s, fut))
        self._publish_status('accepted', 'precheck', res, (x, y, yaw), '目标有效，已下发导航')

    def _on_goal_response(self, seq, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().warn(f'目标响应异常: {exc}')
            if self.active_goal and self.active_goal['seq'] == seq:
                self.active_goal = None
            return
        if handle is None or not getattr(handle, 'accepted', False):
            if self.active_goal and self.active_goal['seq'] == seq:
                self.active_goal = None
            return
        if self.cancel_pending_seq == seq or self.active_goal is None or self.active_goal['seq'] != seq:
            handle.cancel_goal_async()
            return
        self.active_goal_handle = handle
        result_future = handle.get_result_async()
        if result_future is not None:
            result_future.add_done_callback(lambda fut, s=seq: self._on_goal_result(s, fut))

    def _on_goal_result(self, seq, _future):
        if self.active_goal is not None and self.active_goal['seq'] == seq:
            self.active_goal = None
            self.active_goal_handle = None

    def _monitor_active_goal(self):
        if self.active_goal is None or self.costmap_view is None:
            return
        goal = self.active_goal
        res = self.costmap_view.evaluate_goal(
            goal['x'], goal['y'], goal['yaw'], self.footprint, check_connectivity=False
        )
        if res.valid:
            return
        seq = goal['seq']
        handle = self.active_goal_handle
        self.active_goal = None
        self.active_goal_handle = None
        if handle is not None:
            handle.cancel_goal_async()
        else:
            self.cancel_pending_seq = seq
        self._publish_invalid_markers(goal['x'], goal['y'], res.reason)
        detail = f'目标无效（识别到{reason_zh(res.reason)}），已原地停下并取消导航'
        self._publish_status('canceled_invalid', 'active_monitor', res, (goal['x'], goal['y'], goal['yaw']), detail)
        self.get_logger().warn(f"{detail}: ({goal['x']:.2f}, {goal['y']:.2f}), cost={res.cost}")


def main():
    rclpy.init()
    node = GoalGuardNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
