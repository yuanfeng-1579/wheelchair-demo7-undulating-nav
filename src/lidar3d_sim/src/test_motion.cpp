// Deterministic motion of the independent test sensor only. No ROS motion outputs.
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <gazebo_ros/node.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
namespace lidar3d_sim {
class TestMotion : public gazebo::ModelPlugin {
 public:
  void Load(gazebo::physics::ModelPtr model,sdf::ElementPtr sdf) override {
    node_=gazebo_ros::Node::Get(sdf);
    trace_=node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/lidar3d/motion_trace",rclcpp::QoS(1000).reliable());
    model_=model;start_=model->WorldPose();speed_=sdf->Get<double>("speed");
    start_delay_ = sdf->HasElement("start_delay_s") ? sdf->Get<double>("start_delay_s") : .5;
    if (!std::isfinite(start_delay_) || start_delay_ < 0. || start_delay_ > 15.)
      throw std::runtime_error("test start delay outside [0,15] seconds");
    if(speed_<=0 || speed_>1.) throw std::runtime_error("test speed outside (0,1]");
    connection_=gazebo::event::Events::ConnectWorldUpdateBegin([this](const gazebo::common::UpdateInfo & info){
      auto p=start_;p.Pos().X()+=std::clamp((info.simTime.Double()-start_delay_)*speed_,0.,1.5);model_->SetWorldPose(p);
      if(info.simTime.Double()-last_trace_sim_>=.009999) {
        last_trace_sim_=info.simTime.Double();
        const auto wall=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        diagnostic_msgs::msg::DiagnosticArray msg;msg.header.frame_id="lidar3d/world";msg.header.stamp.sec=info.simTime.sec;msg.header.stamp.nanosec=info.simTime.nsec;
        diagnostic_msgs::msg::DiagnosticStatus status;status.name="lidar3d/native_test_motion_pose";status.hardware_id="gazebo_test_sensor_only";status.message="Native physics pose and Linux steady clock; no target labels or commands";
        auto value=[&status](const std::string & key,const auto & val){diagnostic_msgs::msg::KeyValue v;v.key=key;v.value=std::to_string(val);status.values.push_back(v);};
        value("steady_ns",wall);value("x",p.Pos().X());value("y",p.Pos().Y());value("z",p.Pos().Z());
        value("qx",p.Rot().X());value("qy",p.Rot().Y());value("qz",p.Rot().Z());value("qw",p.Rot().W());
        msg.status.push_back(status);trace_->publish(msg);
      }
    });
  }
 private:
  gazebo::physics::ModelPtr model_;ignition::math::Pose3d start_;double speed_;
  double start_delay_ = .5;
  gazebo::event::ConnectionPtr connection_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr trace_;
  double last_trace_sim_=-1.;
};
GZ_REGISTER_MODEL_PLUGIN(TestMotion)
}
