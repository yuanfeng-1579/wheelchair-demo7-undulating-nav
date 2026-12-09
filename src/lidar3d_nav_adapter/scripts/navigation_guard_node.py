#!/usr/bin/python3
"""ROS bridge for the isolated simulation rig; publishes guarded Twist only there."""
from collections import OrderedDict, deque
import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from lidar3d_interfaces.msg import DetectionArray
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
import rclpy

from lidar3d_nav_adapter.guard import MAX_AGE_S, aligned_stamp_age, guard_request, interpolate_pose, relative_pose


def ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


class NavigationGuard(Node):
    def __init__(self):
        super().__init__('simulation_navigation_guard', namespace='/lidar3d/nav_sim')
        self.latest = {}
        self.source_times = OrderedDict()
        self.poses = deque(maxlen=40)
        self.pub = self.create_publisher(Twist,'cmd_vel_guarded',1)
        self.status = self.create_publisher(DiagnosticArray,'guard_status',5)
        for cls,topic,key in [(Twist,'cmd_vel_request','request'), (Odometry,'odom','odom'),
                              (OccupancyGrid,'near_measured','near'),
                              (DetectionArray,'/lidar3d/detections_three','far')]:
            self.create_subscription(cls,topic,lambda msg,k=key:self.accept(k,msg),1)
        self.create_subscription(DiagnosticArray,'/lidar3d/sim_sensor_info',self.native,20)
        self.create_timer(.033,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def accept(self,key,msg):
        old = self.latest.get(key)
        if key != 'request' and old and ns(msg.header.stamp) <= ns(old[0].header.stamp):
            if ns(msg.header.stamp) < ns(old[0].header.stamp):
                self.latest.clear()
                self.source_times.clear()
                self.poses.clear()
            return
        if key == 'odom':
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            sample = (p.x,p.y,yaw)
            stamp = ns(msg.header.stamp)
            if not all(map(math.isfinite,sample)):
                self.latest.pop('odom',None)
                self.poses.clear()
                return
            if self.poses:
                old_stamp, previous = self.poses[-1]
                elapsed = (stamp-old_stamp)*1e-9
                dx, dy, dyaw = relative_pose(sample,previous)
                if math.hypot(dx,dy)>.015+.26*elapsed or abs(dyaw)>.025+.42*elapsed:
                    self.latest.clear()
                    self.source_times.clear()
                    self.poses.clear()
            self.poses.append((stamp,sample))
        self.latest[key] = msg,time.monotonic()

    def native(self,msg):
        if not msg.status:
            return
        value = next((v.value for v in msg.status[0].values if v.key=='pointcloud_publish_steady_ns'),None)
        if value and int(value)>0:
            self.source_times[ns(msg.header.stamp)] = int(value)*1e-9
            while len(self.source_times)>32:
                self.source_times.popitem(last=False)

    def assess(self,wall):
        def stop(reason):
            return dict(linear=0.,angular=0.,action='stop',reason=reason,confirmed_distance_m=0.)

        for key in ('request','odom','near','far'):
            if key not in self.latest:
                return stop('missing_'+key)
            value, arrived = self.latest[key]
            if wall-arrived > (min(.22,MAX_AGE_S) if key=='request' else MAX_AGE_S):
                return stop('stale_'+key)

        near,near_at = self.latest['near']
        far,far_at = self.latest['far']
        odom,_ = self.latest['odom']
        request,_ = self.latest['request']
        ages = [aligned_stamp_age(ns(odom.header.stamp),ns(msg.header.stamp)) for msg in (near,far)]
        if any(age is None for age in ages):
            return stop('unaligned_sensor_stamp')
        near_pose = interpolate_pose(self.poses, ns(near.header.stamp))
        far_pose = interpolate_pose(self.poses, ns(far.header.stamp))
        if near_pose is None or far_pose is None:
            return stop('missing_acquisition_pose')
        current_pose = self.poses[-1][1]
        start = self.source_times.get(ns(far.header.stamp))
        if start is None or not 0<=wall-start<=MAX_AGE_S:
            return stop('stale_far_native_source')
        if near.header.frame_id!='lidar3d/base' or far.header.frame_id!='lidar3d/base' or (
                odom.header.frame_id!='lidar3d/world' or odom.child_frame_id!='lidar3d/base'):
            return stop('invalid_frame')
        q=near.info.origin.orientation
        if abs(q.w-1)>1e-5 or max(abs(q.x),abs(q.y),abs(q.z))>1e-5:
            return stop('invalid_grid_pose')
        if any(abs(v)>1e-8 for v in (request.linear.y,request.linear.z,request.angular.x,request.angular.y)):
            return stop('maneuver_outside_model')
        age = max(wall-start,wall-near_at,wall-far_at,*ages)
        grid = dict(data=near.data,width=near.info.width,height=near.info.height,resolution=near.info.resolution,
                    origin=[near.info.origin.position.x,near.info.origin.position.y,0])
        hazards = []
        for d in far.detections:
            p = d.bbox_pose.position
            hazards.append(dict(center=[p.x,p.y,p.z],size=[d.bbox_size.x,d.bbox_size.y,d.bbox_size.z]))
        return guard_request(grid=grid,detections=hazards,ground_reliable=far.reference_reliable,
                             current_speed=odom.twist.twist.linear.x,requested_v=request.linear.x,
                             requested_w=request.angular.z,input_age_s=age,
                             vehicle_in_grid=relative_pose(current_pose,near_pose),
                             far_in_grid=relative_pose(far_pose,near_pose))

    def tick(self):
        data = self.assess(time.monotonic())
        command = Twist()
        command.linear.x = data['linear']
        command.angular.z = data['angular']
        self.pub.publish(command)
        status = DiagnosticStatus(name='independent_simulation_navigation_guard',
                                  hardware_id='test_rig_only',message=data['reason'])
        status.values = [KeyValue(key=k,value=str(v)) for k,v in data.items()]
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.status.publish(msg)


def main():
    rclpy.init()
    node = NavigationGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
