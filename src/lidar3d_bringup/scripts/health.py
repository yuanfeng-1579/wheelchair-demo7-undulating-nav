#!/usr/bin/python3
"""Readiness only; a fresh ray message never implies safe road or detection."""
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from lidar3d_interfaces.msg import ScanFrame

def main():
    rclpy.init();node=Node('health')
    expected=node.declare_parameter('expect_sensor',False).value
    mode=node.declare_parameter('fusion_mode','single').value;suffix='_three' if mode=='three' else '';detection_topic='/lidar3d/detections'+suffix
    pub=node.create_publisher(DiagnosticArray,'status',10)
    state={'last':None,'frames':0,'valid':False}
    def received(scan):
        count=scan.horizontal_count*scan.vertical_count
        state.update(last=time.monotonic(),frames=state['frames']+1,
            valid=count>0 and all(len(v)==count for v in (scan.ranges,scan.return_state,scan.horizontal_index,scan.vertical_index,scan.azimuth,scan.elevation,scan.time_offset_sec)))
    sub=node.create_subscription(ScanFrame,'scan',received,rclpy.qos.qos_profile_sensor_data) if expected else None
    def publish():
        fresh=state['last'] is not None and time.monotonic()-state['last']<1 and state['valid']
        msg=DiagnosticArray();msg.header.stamp=node.get_clock().now().to_msg()
        status=DiagnosticStatus(level=DiagnosticStatus.WARN,name='lidar3d/readiness',hardware_id='gazebo_cpu_ray' if expected else 'static_simulation_scaffold')
        status.message=('Ray stream ready; perception readiness is on /lidar3d/perception_status'+suffix if fresh else 'Waiting for valid fresh scan; no safety clearance') if expected else 'Stage 1 scaffold: LiDAR and detection are not implemented'
        flags={'stage':'2' if expected else '1','motion_control_enabled':'false','navigation_adapter_enabled':'false',
            'sensor_available':str(bool(fresh)).lower(),'sensor_validated':'false','detection_available':str(node.count_publishers(detection_topic)>0).lower(),'frames_received':str(state['frames']),'fusion_mode':mode,'detection_topic':detection_topic}
        status.values=[KeyValue(key=k,value=v) for k,v in flags.items()];msg.status=[status];pub.publish(msg)
    node.create_timer(.5,publish,clock=Clock(clock_type=ClockType.STEADY_TIME))
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
