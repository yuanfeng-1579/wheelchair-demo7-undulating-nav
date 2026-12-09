#!/usr/bin/python3
"""Process point clouds, poses and explicit startup-area acknowledgement."""
import math
import time,yaml
import numpy as np
from collections import deque
from dataclasses import dataclass
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import Clock,ClockType
from rclpy.qos import DurabilityPolicy,QoSProfile,ReliabilityPolicy
from tf2_ros import Buffer,TransformException,TransformListener
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger
from geometry_msgs.msg import Point,Point32
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from visualization_msgs.msg import Marker,MarkerArray
from lidar3d_interfaces.msg import DetectionArray,Detection,GroundPlane,RoadSurfaceGrid
from lidar3d_perception.cloud import cloud_xyz,cloud_lattice
from lidar3d_perception.temporal import TemporalBuffer
from lidar3d_perception.nearfield_memory import NearFieldMemory
from lidar3d_perception.negative import empty_grid
from lidar3d_perception.geometry import transform_points,default_config
from lidar3d_perception.surface_detector import surface_backend
from lidar3d_perception.surface_model import to_road_surface_msg
from lidar3d_perception.wall_ray_evidence import MappedWallRays, without_wall_returns

@dataclass
class PendingCloud:
    message: PointCloud2
    arrival: float
    prepared: tuple | None = None
    decode_ms: float = 0.
    early_core_ms: float = 0.
    early_publish_monotonic: float = 0.
    preparation_error: str = ''


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('geometric_perception',namespace='/lidar3d')
        self.declare_parameter('config_file','');self.declare_parameter('target_frame','lidar3d/base')
        with open(self.get_parameter('config_file').value) as f:self.config=yaml.safe_load(f) or {}
        self.backend_name = self.declare_parameter('surface_backend', 'baseline_planar').value
        self.backend = surface_backend(self.backend_name)
        self.config.update(self.config.pop('backends', {}).get(self.backend_name, {}))
        self.early_backend = self.declare_parameter('early_backend', 'baseline_planar').value
        if self.early_backend not in ('baseline_planar', 'local_surface', 'disabled'):
            raise ValueError('early_backend must be baseline_planar, local_surface or disabled')
        self.road_surface = self.create_publisher(RoadSurfaceGrid, 'road_surface', 1) if (
            self.backend_name != 'baseline_planar') else None
        self.declare_parameter('fusion_mode','single');self.mode=self.get_parameter('fusion_mode').value
        if self.mode not in ['single','three']:raise ValueError('fusion_mode must be single or three')
        self.temporal=TemporalBuffer();suffix='_three' if self.mode=='three' else ''
        self.frame=self.get_parameter('target_frame').value
        self.world_frame=self.declare_parameter('world_frame','lidar3d/world').value
        self.buffer=Buffer(node=self);self.listener=TransformListener(self.buffer,self)
        self.wall_map = None
        wall_evidence = self.declare_parameter('wall_ray_evidence', False).value
        self.wall_evidence_enabled = (wall_evidence and self.backend_name == 'patchworkpp_local'
                                      and self.world_frame == 'odom' and self.get_parameter('use_sim_time').value)
        if self.wall_evidence_enabled:
            # This isolated simulation initializes odom in the static map coordinates.
            self.create_subscription(OccupancyGrid, '/map', self.update_wall_map, QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.output=self.create_publisher(DetectionArray,'detections'+suffix,10)
        self.tuning = self.declare_parameter('detection_tuning', False).value
        if self.tuning:
            self.config['enhanced_edges'] = True
        self.early_enabled = self.early_backend != 'disabled' and (self.tuning or self.early_backend == 'local_surface')
        if self.early_enabled:
            self.early = self.create_publisher(DetectionArray, 'detections_early', 5)
        self.markers=self.create_publisher(MarkerArray,'detection_markers'+suffix,2)
        self.risk=self.create_publisher(OccupancyGrid,'risk_grid'+suffix,2)
        self.status=self.create_publisher(DiagnosticArray,'perception_status'+suffix,10)
        self.pending = deque(maxlen=2)
        self.skipped_pending = 0
        self.declare_parameter('publish_local_planes', True)
        self.publish_local_planes = self.get_parameter('publish_local_planes').value
        self.declare_parameter('nearfield_enabled', True)
        self.declare_parameter('simulation_cleared_start', False)
        simulation_start = (self.get_parameter('simulation_cleared_start').value
                            and self.get_parameter('use_sim_time').value)
        self.memory = NearFieldMemory(simulation_cleared_start=simulation_start) if (
            self.get_parameter('nearfield_enabled').value and self.config.get('enable_negative',False)) else None
        self.last_near_header = None
        if self.memory is not None:
            self.raw_config = default_config() | self.config
            self.config.update(grid_x_min=-.50, record_terrain_veto=True)
            self.near = self.create_publisher(OccupancyGrid,'nearfield_grid'+suffix,1)
            self.create_service(Trigger,'confirm_start_area'+suffix,self.confirm_start_area)
        self.create_subscription(PointCloud2,'points',self.queue_cloud,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(.005,self.process_pending,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def queue_cloud(self,msg):
        if len(self.pending) == self.pending.maxlen:
            self.skipped_pending += 1
        self.pending.append(PendingCloud(msg,time.monotonic()))

    def process_pending(self):
        now = time.monotonic()
        if self.memory is not None and self.memory.expire(now):
            self.temporal.frames.clear()
            if self.last_near_header is not None:
                self.near.publish(self.grid_message(empty_grid(default_config() | self.config), self.last_near_header))
        if not self.pending:
            return
        packet = self.pending[-1]
        msg, arrival = packet.message, packet.arrival
        stamp = Time.from_msg(msg.header.stamp)
        base_ready = msg.header.frame_id == self.frame or self.buffer.can_transform(self.frame,msg.header.frame_id,stamp)
        pose_needed = self.mode == 'three' or self.memory is not None or self.wall_map is not None
        pose_ready = not pose_needed or self.buffer.can_transform(self.world_frame,self.frame,stamp)
        # Consume the freshest packet. Allow TF a short wall-time deadline if
        # DDS delivers the point cloud first, then fall back conservatively.
        if not base_ready and now-arrival < .08:
            return
        if self.wall_map is not None and base_ready and not pose_ready and now-arrival < .15:
            return
        if base_ready and self.early_enabled and not packet.early_publish_monotonic:
            self.publish_early(packet)
        if self.wall_map is None and base_ready and not pose_ready and time.monotonic()-arrival < .04:
            return
        self.skipped_pending += len(self.pending)-1
        self.pending.clear()
        self.cloud(msg,received_monotonic=arrival,packet=packet)

    def confirm_start_area(self, request, response):
        response.success = self.memory.confirm(time.monotonic(), self.get_clock().now().nanoseconds)
        response.message = (
            'Acknowledged x=-0.50..0.95 m, y=-0.55..0.55 m at the checked stationary pose'
            if response.success else 'Acknowledgement requires a fresh scan, pose and stationary observation')
        return response

    def grid_message(self, data, header):
        grid = OccupancyGrid()
        grid.header = header
        grid.info.resolution = data['resolution']
        grid.info.width = data['width']
        grid.info.height = data['height']
        grid.info.origin.position.x = data['origin'][0]
        grid.info.origin.position.y = data['origin'][1]
        grid.info.origin.orientation.w = 1.
        grid.data = data['data']
        return grid

    @staticmethod
    def planar_pose(pose):
        if pose is None:
            return None
        (x,y,z), (qx,qy,qz,qw) = pose
        if not np.isfinite([x,y,z,qx,qy,qz,qw]).all():
            return None
        # This research map models locally planar SE(2) motion only.
        if abs(qx) > .07 or abs(qy) > .07 or abs(z) > .15:
            return None
        norm = math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw)
        if abs(norm-1) > .005:
            return None
        return x,y,math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))

    def decode_cloud(self, msg):
        xyz=cloud_xyz(msg);lattice=cloud_lattice(msg) if self.config.get('enable_negative',False) else None
        if msg.header.frame_id!=self.frame:
            t=self.buffer.lookup_transform(self.frame,msg.header.frame_id,Time.from_msg(msg.header.stamp)).transform
            translation=[t.translation.x,t.translation.y,t.translation.z];rotation=[t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w]
            xyz=transform_points(xyz,translation,rotation)
            if lattice is not None:
                lattice['directions']=transform_points(lattice['directions'],[0,0,0],rotation);lattice['origin']=translation
        if lattice is not None:
            lattice['xyz'] = xyz
        return xyz, lattice

    def update_wall_map(self, message):
        self.wall_map = None
        if message.header.frame_id != 'map':
            return
        info = message.info
        p, q = info.origin.position, info.origin.orientation
        origin = self.planar_pose(((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))
        if origin is None:
            return
        try:
            cells = np.asarray(message.data).reshape(info.height, info.width)
            self.wall_map = MappedWallRays(cells, info.resolution, origin[:2], origin[2])
        except ValueError as exc:
            self.get_logger().warn(f'Wall occupancy map rejected: {exc}')

    def world_pose(self, stamp):
        t = self.buffer.lookup_transform(self.world_frame, self.frame, stamp).transform
        p, q = t.translation, t.rotation
        return ([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])

    def with_wall_evidence(self, lattice, pose):
        if lattice is None or self.wall_map is None or pose is None:
            return lattice
        return lattice | {'wall_evidence': (self.wall_map, pose)}

    def detection_message(self, msg, result, fusion, mode):
        out=DetectionArray();out.header.stamp=msg.header.stamp;out.header.frame_id=self.frame
        out.mode=mode;out.frames_used=fusion['frames_used'];out.observation_window_sec=fusion['window_sec'];out.pose_compensated=fusion['pose_compensated']
        out.reference_reliable=result['reference_reliable']
        planes = result['planes']
        for p in planes if self.publish_local_planes else planes[:1]:
            plane=GroundPlane();plane.header=out.header
            for k in ['a','b','c','rmse','reliability','valid','fitted_points']:setattr(plane,k,p[k])
            for name,key in [('region_center','center'),('region_extent','extent'),('normal','normal')]:
                for axis,value in zip('xyz',p[key]):setattr(getattr(plane,name),axis,float(value))
            out.reference_planes.append(plane)
        for i,p in enumerate(result['detections']):
            d=Detection();d.classification=p['classification'];d.track_id=i
            for k in ['observed_height','height_valid','observed_depth','depth_valid','effective_points','confidence','observed_area']:setattr(d,k,p[k])
            for axis,value,size in zip('xyz',p['center'],p['size']):
                setattr(d.bbox_pose.position,axis,float(value));setattr(d.bbox_size,axis,float(size))
            d.bbox_pose.orientation.w=1.
            d.observed_boundary=[Point32(x=x,y=y,z=z) for x,y,z in p['boundary']];out.detections.append(d)
        out.output_stamp=self.get_clock().now().to_msg()
        return out

    def publish_early(self, packet):
        if self.early_backend == 'local_surface':
            from lidar3d_perception.local_surface import current_frame_warning_local as warning
        else:
            from lidar3d_perception.edge_warning import current_frame_warning as warning

        started = time.monotonic()
        reliable, objects = False, []
        try:
            packet.prepared = self.decode_cloud(packet.message)
            ready = time.monotonic()
            packet.decode_ms = (ready-started)*1000
            xyz, lattice = packet.prepared
            if self.early_backend == 'local_surface' and self.wall_map is not None and lattice is not None:
                try:
                    pose = self.world_pose(Time.from_msg(packet.message.header.stamp))
                except TransformException:
                    pose = None
                lattice = self.with_wall_evidence(lattice, pose)
            reliable, objects = warning(xyz, lattice, self.config)
            packet.early_core_ms = (time.monotonic()-ready)*1000
        except (TypeError, ValueError, RuntimeError) as exc:
            if packet.prepared is None:
                packet.preparation_error = str(exc)
            self.get_logger().warn(f'Provisional warning input rejected: {exc}', throttle_duration_sec=2.)
        early = self.detection_message(packet.message,
            dict(reference_reliable=reliable, planes=[], detections=objects),
            dict(frames_used=1, window_sec=0., pose_compensated=False),
            DetectionArray.SINGLE_FRAME)
        self.early.publish(early)
        packet.early_publish_monotonic = time.monotonic()

    def cloud(self,msg,received_monotonic=None,packet=None):
        processing_start=time.monotonic()
        arrival=processing_start if received_monotonic is None else received_monotonic
        decode_ms=packet.decode_ms if packet else 0.
        fusion_ms=0.
        error=''
        fusion=dict(frames_used=1,window_sec=0.,pose_compensated=False,reset_reason='')
        pose = None
        wall_evidence_active = False
        sample_time = Time.from_msg(msg.header.stamp)
        try:
            if packet and packet.preparation_error:
                raise ValueError(packet.preparation_error)
            if packet and packet.prepared is not None:
                xyz,lattice=packet.prepared
            else:
                xyz,lattice=self.decode_cloud(msg)
                decode_ms=(time.monotonic()-processing_start)*1000
            if self.mode == 'three' or self.memory is not None or self.wall_map is not None:
                try:
                    pose = self.world_pose(sample_time)
                except Exception:
                    error='World pose unavailable; no near-field history'
            wall_lattice = self.with_wall_evidence(lattice, pose)
            if self.mode=='three':
                frame_xyz = xyz
                if self.wall_map is not None and pose is not None and wall_lattice is not None:
                    frame_xyz, wall_lattice = without_wall_returns(xyz, wall_lattice)
                    wall_lattice = wall_lattice | {'wall_xyz_cleaned': True}
                fusion_start = time.monotonic()
                fusion=self.temporal.push(sample_time.nanoseconds,frame_xyz,pose)
                fusion_ms=(time.monotonic()-fusion_start)*1000
                xyz=fusion['xyz']
            lattice = wall_lattice
            wall_evidence_active = lattice is not None and 'wall_evidence' in lattice
            result=self.backend(xyz,self.config,lattice=lattice)
        except Exception as exc:
            error=str(exc);result=dict(reference_reliable=False,planes=[],detections=[],processing_ms=0.)
            if self.config.get('enable_negative',False):
                c=default_config();c.update(self.config);result['risk_grid']=empty_grid(c)
        serialized_at = time.monotonic()
        out = self.detection_message(msg, result, fusion,
            DetectionArray.THREE_FRAME if self.mode=='three' else DetectionArray.SINGLE_FRAME)
        serialize_ms = (time.monotonic()-serialized_at)*1000
        self.output.publish(out)
        alarm_published = time.monotonic()
        if self.road_surface is not None and result.get('road_surface') is not None:
            self.road_surface.publish(to_road_surface_msg(result['road_surface'], out.header,
                                                           result.get('road_surface_hazard')))
        memory_data = None
        if 'risk_grid' in result:
            current = result['risk_grid']
            if self.memory is not None:
                data_age = (self.get_clock().now().nanoseconds-sample_time.nanoseconds)*1e-9
                memory_data = self.memory.update(
                    result.get('nearfield_observation',current), result.get('terrain_veto', [False]*len(current['data'])),
                    self.planar_pose(pose),sample_time.nanoseconds,alarm_published,
                    reliable=result['reference_reliable'] and 'terrain_veto' in result
                    and -.12 <= data_age <= self.memory.silence_s)
                self.near.publish(self.grid_message(memory_data,out.header))
                self.last_near_header = out.header
                # Leave the standard per-frame topic on its original extent.
                crop = empty_grid(self.raw_config)
                offset = round((crop['origin'][0]-current['origin'][0])/current['resolution'])
                raw_values = np.asarray(current['data']).reshape(current['height'],current['width'])
                crop['data'] = raw_values[:,offset:offset+crop['width']].ravel().tolist()
                current = crop
            self.risk.publish(self.grid_message(current,out.header))
        if self.markers.get_subscription_count() > 0:
            self.publish_markers(out)
        end=time.monotonic();status=DiagnosticStatus(name='lidar3d/geometric_perception',hardware_id=(
            'cpu_geometric_baseline' if self.backend_name == 'baseline_planar' else self.backend_name),
            level=DiagnosticStatus.OK if out.reference_reliable else DiagnosticStatus.WARN,
            message=error or ('Single-frame observed geometry; no road-safety clearance' if out.reference_reliable else 'Insufficient road evidence'))
        values=dict(input_stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec,
            input_arrival_monotonic=arrival,output_monotonic=end,alarm_publish_monotonic=alarm_published,
            decode_ms=decode_ms, fusion_ms=fusion_ms, serialize_ms=serialize_ms,
            early_core_ms=packet.early_core_ms if packet else 0.,
            early_publish_monotonic=packet.early_publish_monotonic if packet else 0.,
            skipped_pending=self.skipped_pending,nearfield_history_cells=memory_data['history_cells'] if memory_data else 0,
            nearfield_manual_cells=memory_data['manual_cells'] if memory_data else 0,
            nearfield_startup_cells=memory_data['startup_cells'] if memory_data else 0,
            nearfield_status=memory_data['memory_status'] if memory_data else 'disabled',core_processing_ms=result['processing_ms'],
            callback_ms=(end-processing_start)*1000,queue_wait_ms=(processing_start-arrival)*1000,input_to_output_ms=(end-arrival)*1000,detections=len(out.detections),reference_reliable=out.reference_reliable,error=error,frames_used=fusion['frames_used'],window_sec=fusion['window_sec'],pose_compensated=fusion['pose_compensated'],reset_reason=fusion['reset_reason'])
        if self.wall_evidence_enabled:
            values['wall_ray_evidence_active'] = wall_evidence_active
        status.values=[KeyValue(key=k,value=str(v)) for k,v in values.items()]
        diag=DiagnosticArray();diag.header=out.header;diag.status=[status];self.status.publish(diag)
    def publish_markers(self,out):
        markers=[Marker(header=out.header,action=Marker.DELETEALL)]
        for i,d in enumerate(out.detections):
            cube=Marker(header=out.header,ns='observed_obstacles',id=3*i,type=Marker.CUBE,action=Marker.ADD)
            cube.pose=d.bbox_pose;cube.scale=d.bbox_size;cube.color.r=1.;cube.color.g=.25;cube.color.a=.55;markers.append(cube)
            text=Marker(header=out.header,ns='observed_obstacles',id=3*i+1,type=Marker.TEXT_VIEW_FACING,action=Marker.ADD)
            text.pose.position.x=d.bbox_pose.position.x;text.pose.position.y=d.bbox_pose.position.y;text.pose.position.z=d.bbox_pose.position.z+.15
            text.pose.orientation.w=1.;text.scale.z=.065;text.color.r=text.color.g=text.color.b=text.color.a=1.
            text.text=(f'Stone h={d.observed_height*100:.1f}cm' if d.classification==1 else f'Pit depth={d.observed_depth*100:.1f}cm' if d.depth_valid else 'Suspected negative / depth invalid')+f' n={d.effective_points}';markers.append(text)
        lines=Marker(header=out.header,ns='local_reference',id=0,type=Marker.LINE_LIST,action=Marker.ADD)
        lines.pose.orientation.w=1.;lines.scale.x=.003;lines.color.g=.9;lines.color.a=.5
        for p in out.reference_planes[1:]:
            x,y=p.region_center.x,p.region_center.y;dx,dy=p.region_extent.x/2,p.region_extent.y/2
            corners=[(x-dx,y-dy),(x+dx,y-dy),(x+dx,y+dy),(x-dx,y+dy)]
            for j in range(4):
                for px,py in [corners[j],corners[(j+1)%4]]:lines.points.append(Point(x=px,y=py,z=p.a*px+p.b*py+p.c))
        markers.append(lines);self.markers.publish(MarkerArray(markers=markers))
def main():
    rclpy.init();node=PerceptionNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
