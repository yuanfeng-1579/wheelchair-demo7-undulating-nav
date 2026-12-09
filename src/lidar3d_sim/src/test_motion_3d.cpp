#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>

namespace lidar3d_sim {
class TestMotion3D : public gazebo::ModelPlugin {
 public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr settings) override {
    model_ = std::move(model);
    speed_ = settings->Get<double>("speed");
    delay_ = settings->Get<double>("start_delay_s");
    if (!(speed_ > 0 && speed_ <= 1 && delay_ >= 0 && delay_ <= 15)) {
      throw std::runtime_error("invalid test rig speed or delay");
    }
    std::istringstream input(settings->Get<std::string>("waypoints"));
    Waypoint entry;
    while (input >> entry.x) {
      if (!(input >> entry.z >> entry.pitch) || !std::isfinite(entry.x) || !std::isfinite(entry.z) ||
          !std::isfinite(entry.pitch) || (!path_.empty() && entry.x <= path_.back().x)) {
        throw std::runtime_error("test rig waypoints require finite x/z/pitch and increasing x");
      }
      path_.push_back(entry);
    }
    if (path_.size() < 2 || !input.eof()) throw std::runtime_error("test rig requires a waypoint table");
    node_ = gazebo_ros::Node::Get(settings);
    trace_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/lidar3d/motion_trace", 20);
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
        [this](const gazebo::common::UpdateInfo& info) { Update(info); });
  }

 private:
  struct Waypoint { double x, z, pitch; };

  void Update(const gazebo::common::UpdateInfo& info) {
    const auto sim = info.simTime.Double();
    const auto x = std::clamp(path_.front().x + (sim - delay_) * speed_, path_.front().x, path_.back().x);
    auto far = std::upper_bound(path_.begin(), path_.end(), x,
                                [](double pos, const Waypoint& entry) { return pos < entry.x; });
    if (far == path_.end()) --far;
    const auto near = far - 1;
    const auto fraction = (x - near->x) / (far->x - near->x);
    const auto z = near->z + fraction * (far->z - near->z);
    const auto pitch = near->pitch + fraction * (far->pitch - near->pitch);
    const ignition::math::Pose3d pose(x, 0, z, 0, pitch, 0);
    model_->SetWorldPose(pose);
    if (sim - last_trace_ < .019999) return;
    last_trace_ = sim;
    const auto steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.frame_id = "undulating_test_world";
    message.header.stamp.sec = info.simTime.sec;
    message.header.stamp.nanosec = info.simTime.nsec;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "lidar3d/undulating_motion_pose";
    status.hardware_id = "gazebo_kinematic_rig";
    const auto add = [&status](const std::string& key, const auto& data) {
      diagnostic_msgs::msg::KeyValue value;
      value.key = key;
      value.value = std::to_string(data);
      status.values.push_back(value);
    };
    add("steady_ns", steady);
    add("x", x);
    add("y", 0.0);
    add("z", z);
    add("pitch", pitch);
    add("qx", pose.Rot().X());
    add("qy", pose.Rot().Y());
    add("qz", pose.Rot().Z());
    add("qw", pose.Rot().W());
    message.status.push_back(status);
    trace_->publish(message);
  }

  gazebo::physics::ModelPtr model_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr trace_;
  std::vector<Waypoint> path_;
  double speed_ = 0, delay_ = 0, last_trace_ = -1;
  gazebo::event::ConnectionPtr connection_;
};

GZ_REGISTER_MODEL_PLUGIN(TestMotion3D)
}
