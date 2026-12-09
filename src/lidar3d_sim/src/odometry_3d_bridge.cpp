#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "odometry_3d_pose.hpp"

namespace lidar3d_sim {
namespace {
template<typename Message>
void SetVector(Message& message, const ignition::math::Vector3d& vector) {
  message.x = vector.X();
  message.y = vector.Y();
  message.z = vector.Z();
}

void SetRotation(geometry_msgs::msg::Quaternion& message, const ignition::math::Quaterniond& rotation) {
  message.x = rotation.X();
  message.y = rotation.Y();
  message.z = rotation.Z();
  message.w = rotation.W();
}

geometry_msgs::msg::TransformStamped Transform(const char* parent, const char* child,
                                                const builtin_interfaces::msg::Time& stamp,
                                                const ignition::math::Pose3d& pose) {
  geometry_msgs::msg::TransformStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = parent;
  message.child_frame_id = child;
  SetVector(message.transform.translation, pose.Pos());
  SetRotation(message.transform.rotation, pose.Rot());
  return message;
}

nav_msgs::msg::Odometry Odometry(const char* child, const builtin_interfaces::msg::Time& stamp,
                                  const ignition::math::Pose3d& pose, const ignition::math::Vector3d& linear,
                                  const ignition::math::Vector3d& angular) {
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp;
  message.header.frame_id = "odom";
  message.child_frame_id = child;
  SetVector(message.pose.pose.position, pose.Pos());
  SetRotation(message.pose.pose.orientation, pose.Rot());
  SetVector(message.twist.twist.linear, pose.Rot().RotateVectorReverse(linear));
  SetVector(message.twist.twist.angular, pose.Rot().RotateVectorReverse(angular));
  return message;
}
}

class Odometry3DBridge : public gazebo::ModelPlugin {
 public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr settings) override {
    model_ = std::move(model);
    node_ = gazebo_ros::Node::Get(settings);
    transforms_ = node_->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 100);
    planar_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    full_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom_3d", 10);
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
        [this](const gazebo::common::UpdateInfo& info) { Update(info); });
  }

 private:
  void Update(const gazebo::common::UpdateInfo& info) {
    const auto now = info.simTime;
    if (published_ && now >= last_ && (now - last_) < gazebo::common::Time(0, 20'000'000)) return;
    last_ = now;
    published_ = true;
    builtin_interfaces::msg::Time stamp;
    stamp.sec = now.sec;
    stamp.nanosec = now.nsec;
    const auto world = model_->WorldPose();
    const auto split = SplitOdometryPose(world);
    const auto linear = model_->WorldLinearVel();
    const auto angular = model_->WorldAngularVel();
    tf2_msgs::msg::TFMessage tf;
    tf.transforms.push_back(Transform("odom", "base_footprint", stamp, split.planar));
    tf.transforms.push_back(Transform("base_footprint", "base_footprint_3d", stamp, split.residual));
    transforms_->publish(tf);
    planar_->publish(Odometry("base_footprint", stamp, split.planar,
                              {linear.X(), linear.Y(), 0.0}, {0.0, 0.0, angular.Z()}));
    full_->publish(Odometry("base_footprint_3d", stamp, world, linear, angular));
  }

  gazebo::physics::ModelPtr model_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr transforms_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr planar_, full_;
  gazebo::common::Time last_;
  bool published_ = false;
  gazebo::event::ConnectionPtr update_;
};

GZ_REGISTER_MODEL_PLUGIN(Odometry3DBridge)
}
