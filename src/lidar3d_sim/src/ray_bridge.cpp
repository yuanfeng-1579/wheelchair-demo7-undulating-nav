#include <gazebo/common/Plugin.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/sensors/GpuRaySensor.hh>
#include <gazebo/physics/MultiRayShape.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <lidar3d_interfaces/msg/scan_frame.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <atomic>
#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include "lidar3d_sim/scan_geometry.hpp"

namespace lidar3d_sim {
using Scan = lidar3d_interfaces::msg::ScanFrame;
using Cloud = sensor_msgs::msg::PointCloud2;
struct Point {float x,y,z,range,azimuth,elevation; uint16_t horizontal,vertical; uint8_t state,pad[3];};
static_assert(sizeof(Point)==32,"cloud layout changed");
int64_t steady_ns() {return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
class RayBridge : public gazebo::SensorPlugin {
 public:
  ~RayBridge() override {updated_.reset();subscriber_.reset();}
  void Load(gazebo::sensors::SensorPtr parent,sdf::ElementPtr sdf) override {
    cpu_sensor_ = std::dynamic_pointer_cast<gazebo::sensors::RaySensor>(parent);
    gpu_sensor_ = std::dynamic_pointer_cast<gazebo::sensors::GpuRaySensor>(parent);
    if (!cpu_sensor_ && !gpu_sensor_) {
      throw std::runtime_error("lidar3d bridge requires ray or gpu_ray");
    }
    sensor_ = parent;
    node_=gazebo_ros::Node::Get(sdf);
    publish_pose_=sdf->HasElement("publish_world_pose") && sdf->Get<bool>("publish_world_pose");
    if(publish_pose_) tf_=node_->create_publisher<tf2_msgs::msg::TFMessage>("/lidar3d/tf",rclcpp::QoS(100).reliable());
    frame_=sdf->HasElement("frame_name")?sdf->Get<std::string>("frame_name"):"lidar3d/lidar";
    scans_=node_->create_publisher<Scan>("scan",rclcpp::QoS(5).reliable());
    clouds_=node_->create_publisher<Cloud>("points",rclcpp::QoS(5).reliable());
    info_=node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("sim_sensor_info",rclcpp::QoS(1).reliable().transient_local());
    transport_=gazebo::transport::NodePtr(new gazebo::transport::Node());
    transport_->Init(sensor_->WorldName());
    updated_=sensor_->ConnectUpdated([this]{const auto now=steady_ns();if(native_updates_.fetch_add(1)==0) native_first_.store(now);native_last_.store(now);});
    focused_=sdf->HasElement("focused_lattice") && sdf->Get<bool>("focused_lattice");
    if (focused_) ConfigureFocusedRays();
    const auto scan_topic = gpu_sensor_ ? gpu_sensor_->Topic() : cpu_sensor_->Topic();
    subscriber_ = transport_->Subscribe(scan_topic, &RayBridge::OnScan, this);
    sensor_->SetActive(true);
    RCLCPP_INFO(node_->get_logger(), "Full-lattice %s Ray bridge active",
      gpu_sensor_ ? "GPU" : "CPU");
  }
 private:
  void ConfigureFocusedRays() {
    if (!cpu_sensor_) throw std::runtime_error("focused lattice requires native CPU ray");
    auto shape=cpu_sensor_->LaserShape();
    const auto h=shape->GetSampleCount(), v=shape->GetVerticalSampleCount();
    if (h!=360 || v!=128 || shape->RayCount()!=46080 ||
        shape->GetScanResolution()!=1. || shape->GetVerticalScanResolution()!=1.)
      throw std::runtime_error("focused lattice requires 360 by 128 physical rays");
    const auto standard=make_beams(h,v,shape->MinAngle().Radian(),shape->MaxAngle().Radian(),
                                   shape->VerticalMinAngle().Radian(),shape->VerticalMaxAngle().Radian());
    focused_beams_=make_focused_beams(h,shape->MinAngle().Radian(),shape->MaxAngle().Radian());
    const double minimum=shape->GetMinRange(), maximum=shape->GetMaxRange();
    for (unsigned i=0;i<shape->RayCount();++i) {
      ignition::math::Vector3d start, end;
      shape->Ray(i)->RelativePoints(start,end);
      const auto & a=standard[i].direction;
      const auto & b=focused_beams_[i].direction;
      const auto origin=start-ignition::math::Vector3d(a[0],a[1],a[2])*minimum;
      const ignition::math::Vector3d direction(b[0],b[1],b[2]);
      if (!shape->SetRay(i,origin+direction*minimum,origin+direction*maximum))
        throw std::runtime_error("could not configure a physical focused ray");
    }
    RCLCPP_INFO(node_->get_logger(),"Configured 46080 native collision rays with focused rows");
  }

  void OnScan(ConstLaserScanStampedPtr & message) {
    ++received_;const auto now=steady_ns();if(received_==1) bridge_first_=now;
    const auto & native=message->scan();
    const uint32_t h=native.count(),v=native.vertical_count();
    const size_t n=static_cast<size_t>(h)*v;
    if(!h || !v || n!=static_cast<size_t>(native.ranges_size()) || h>65535 || v>65535) {
      ++rejected_;RCLCPP_ERROR(node_->get_logger(),"Rejected inconsistent native ray lattice");return;
    }
    if(beams_.empty()) {
      beams_=focused_ ? std::move(focused_beams_) :
        make_beams(h,v,native.angle_min(),native.angle_max(),native.vertical_angle_min(),native.vertical_angle_max());
      template_.header.frame_id=frame_;template_.horizontal_count=h;template_.vertical_count=v;
      template_.range_min=native.range_min();template_.range_max=native.range_max();
      template_.ranges.resize(n);template_.return_state.resize(n);
      for(const auto & b:beams_) {
        template_.horizontal_index.push_back(b.horizontal);template_.vertical_index.push_back(b.vertical);
        template_.azimuth.push_back(b.azimuth);template_.elevation.push_back(b.elevation);template_.time_offset_sec.push_back(0.f);
      }
      cloud_.header.frame_id=frame_;cloud_.height=v;cloud_.width=h;cloud_.point_step=sizeof(Point);cloud_.row_step=cloud_.point_step*h;
      const uint16_t one=1;cloud_.is_bigendian=(*reinterpret_cast<const uint8_t*>(&one)==0);cloud_.is_dense=false;
      auto field=[this](const char * name,uint32_t offset,uint8_t type) {
        sensor_msgs::msg::PointField f;f.name=name;f.offset=offset;f.datatype=type;f.count=1;cloud_.fields.push_back(f);};
      for(const auto & f:std::vector<std::pair<const char*,uint32_t>>{{"x",0},{"y",4},{"z",8},{"range",12},{"azimuth",16},{"elevation",20}})
        field(f.first,f.second,sensor_msgs::msg::PointField::FLOAT32);
      field("horizontal_index",24,sensor_msgs::msg::PointField::UINT16);field("vertical_index",26,sensor_msgs::msg::PointField::UINT16);
      field("return_state",28,sensor_msgs::msg::PointField::UINT8);
    }
    if(n!=beams_.size() || h!=template_.horizontal_count || v!=template_.vertical_count) {
      ++rejected_;RCLCPP_ERROR(node_->get_logger(),"Native ray dimensions changed during one run");return;
    }
    Scan out=template_;out.sequence=received_;
    out.header.stamp.sec=message->time().sec();out.header.stamp.nanosec=message->time().nsec();out.scan_end=out.header.stamp;
    const bool need_cloud=clouds_->get_subscription_count()>0;
    if(need_cloud) cloud_.data.resize(n*sizeof(Point));
    const float nan=std::numeric_limits<float>::quiet_NaN();
    for(size_t i=0;i<n;++i) {
      const double r=native.ranges(static_cast<int>(i));const auto state=classify_range(r,native.range_min(),native.range_max());
      out.ranges[i]=static_cast<float>(r);out.return_state[i]=state;
      if(need_cloud) {
        const auto & b=beams_[i];Point point{nan,nan,nan,static_cast<float>(r),b.azimuth,b.elevation,b.horizontal,b.vertical,state,{0,0,0}};
        if(state==0) {point.x=r*b.direction[0];point.y=r*b.direction[1];point.z=r*b.direction[2];}
        std::memcpy(cloud_.data.data()+i*sizeof(Point),&point,sizeof(Point));
      }
    }
    if(publish_pose_) {
      // Acquisition pose comes from the same native ray message, never target labels.
      const auto p=gazebo::msgs::ConvertIgn(native.world_pose());
      const auto base=p.Pos()-p.Rot().RotateVector(ignition::math::Vector3d(0,0,.6));
      geometry_msgs::msg::TransformStamped t;t.header.stamp=out.header.stamp;t.header.frame_id="lidar3d/world";t.child_frame_id="lidar3d/base";
      t.transform.translation.x=base.X();t.transform.translation.y=base.Y();t.transform.translation.z=base.Z();
      t.transform.rotation.x=p.Rot().X();t.transform.rotation.y=p.Rot().Y();t.transform.rotation.z=p.Rot().Z();t.transform.rotation.w=p.Rot().W();
      tf2_msgs::msg::TFMessage tf;tf.transforms.push_back(t);tf_->publish(tf);
    }
    scans_->publish(out);++published_;
    int64_t cloud_publish_wall=0;
    if(need_cloud) {cloud_.header=out.header;cloud_publish_wall=steady_ns();clouds_->publish(cloud_);++cloud_published_;}
    diagnostic_msgs::msg::DiagnosticArray info;info.header=out.header;
    diagnostic_msgs::msg::DiagnosticStatus status;status.level=0;status.name="lidar3d/simulation_sensor";status.hardware_id=gpu_sensor_ ? "gazebo_gpu_ray" : "gazebo_cpu_ray";
    status.message="Simulation readback only; no target truth in scan or points";
    auto value=[&status](const std::string & k,const auto & v) {diagnostic_msgs::msg::KeyValue kv;kv.key=k;kv.value=std::to_string(v);status.values.push_back(kv);};
    const auto pose=gazebo::msgs::ConvertIgn(native.world_pose());const auto rpy=pose.Rot().Euler();
    value("world_x",pose.Pos().X());value("world_y",pose.Pos().Y());value("world_z",pose.Pos().Z());
    value("world_roll",rpy.X());value("world_pitch",rpy.Y());value("world_yaw",rpy.Z());
    const auto ray_count = gpu_sensor_
      ? gpu_sensor_->RayCount() * gpu_sensor_->VerticalRayCount()
      : cpu_sensor_->LaserShape()->RayCount();
    value("physical_ray_count", ray_count);
    value("gpu_ray_backend", static_cast<bool>(gpu_sensor_));
    value("focused_lattice",focused_);
    value("horizontal_count",h);value("vertical_count",v);
    value("horizontal_min_rad",native.angle_min());value("horizontal_max_rad",native.angle_max());
    value("vertical_min_rad",native.vertical_angle_min());value("vertical_max_rad",native.vertical_angle_max());
    value("range_min_m",native.range_min());value("range_max_m",native.range_max());value("configured_update_hz",sensor_->UpdateRate());
    const auto updates=native_updates_.load();const auto duration=native_last_.load()-native_first_.load();
    value("native_sensor_updates",updates);value("native_update_wall_hz",updates>1 && duration>0?(updates-1)*1e9/duration:0.);
    value("pointcloud_publish_steady_ns",cloud_publish_wall);
    value("bridge_callback_steady_ns",now);
    value("bridge_received",received_);value("bridge_published",published_);value("bridge_rejected",rejected_);value("cloud_published",cloud_published_);
    value("bridge_input_wall_hz",received_>1?(received_-1)*1e9/(now-bridge_first_):0.);
    info.status.push_back(status);info_->publish(info);
  }
  gazebo::sensors::SensorPtr sensor_;
  gazebo::sensors::RaySensorPtr cpu_sensor_;
  gazebo::sensors::GpuRaySensorPtr gpu_sensor_;
  gazebo::transport::NodePtr transport_;
  gazebo::transport::SubscriberPtr subscriber_;
  gazebo::event::ConnectionPtr updated_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<Scan>::SharedPtr scans_;
  rclcpp::Publisher<Cloud>::SharedPtr clouds_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr info_;
  bool publish_pose_=false;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_;
  bool focused_=false;
  std::vector<Beam> focused_beams_;
  std::string frame_;std::vector<Beam> beams_;Scan template_;Cloud cloud_;
  uint64_t received_=0,published_=0,rejected_=0,cloud_published_=0;int64_t bridge_first_=0;
  std::atomic<uint64_t> native_updates_{0};std::atomic<int64_t> native_first_{0},native_last_{0};
};
GZ_REGISTER_SENSOR_PLUGIN(RayBridge)
}
