// Independent low-speed kinematic rig with an actual Gazebo near-field raster.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace lidar3d_sim {
class NavigationRig : public gazebo::ModelPlugin {
  using Clock = std::chrono::steady_clock;
  using Pose = ignition::math::Pose3d;
  using Vec = ignition::math::Vector3d;
  static constexpr double res = .05, x0 = -.60, y0 = -.65;
  static constexpr int width = 43, height = 26;

 public:
  ~NavigationRig() override { update_.reset(); commands_.reset(); loss_.reset(); }

  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    node_ = gazebo_ros::Node::Get(sdf);
    ray_ = boost::dynamic_pointer_cast<gazebo::physics::RayShape>(
      model_->GetWorld()->Physics()->CreateShape("ray",gazebo::physics::CollisionPtr()));
    if (!ray_) {throw std::runtime_error("navigation rig requires actual Gazebo collision rays");}
    near_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>("/lidar3d/nav_sim/near_measured",2);
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/lidar3d/nav_sim/odom",2);
    commands_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "/lidar3d/nav_sim/cmd_vel_guarded",1,[this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto v=msg->linear.x;
        const auto w=msg->angular.z;
        allowed_v_=0.;
        allowed_w_=0.;
        if (std::isfinite(v) && std::isfinite(w) && v>=0 && v<=.25001 && std::abs(w)<=1.6*v+.0001) {
          allowed_v_=v;
          allowed_w_=w;
        }
        command_at_=Clock::now();
      });
    loss_ = node_->create_service<std_srvs::srv::SetBool>("/lidar3d/nav_sim/set_near_sensor",
      [this](const std_srvs::srv::SetBool::Request::SharedPtr request,
             std_srvs::srv::SetBool::Response::SharedPtr response) {
        near_enabled_.store(request->data);
        response->success=true;
      });
    update_=gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo& tick){Tick(tick);});
  }

 private:
  void Tick(const gazebo::common::UpdateInfo& tick) {
    const double t=tick.simTime.Double();
    const double dt=std::clamp(t-last_time_,0.,.02);
    last_time_=t;
    double target_v=0., target_w=0.;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::chrono::duration<double>(Clock::now()-command_at_).count()<.20) {
        target_v=allowed_v_;
        target_w=allowed_w_;
      }
    }
    // Kinematic model reproduces the assumed .60 m/s² braking limit.
    velocity_+=std::clamp(target_v-velocity_,-.60*dt,.35*dt);
    const double yaw_rate=target_v>1e-6 ? target_w*velocity_/target_v : 0.;
    auto pose=model_->WorldPose();
    const double yaw=pose.Rot().Yaw();
    pose.Pos().X()+=velocity_*dt*std::cos(yaw+yaw_rate*dt/2);
    pose.Pos().Y()+=velocity_*dt*std::sin(yaw+yaw_rate*dt/2);
    pose.Rot()=ignition::math::Quaterniond(0,0,yaw+yaw_rate*dt);
    model_->SetWorldPose(pose);
    if (t-last_pose_>=.019999) {
      last_pose_=t;
      nav_msgs::msg::Odometry odom;
      odom.header.stamp.sec=tick.simTime.sec;
      odom.header.stamp.nanosec=tick.simTime.nsec;
      odom.header.frame_id="lidar3d/world";
      odom.child_frame_id="lidar3d/base";
      odom.pose.pose.position.x=pose.Pos().X();
      odom.pose.pose.position.y=pose.Pos().Y();
      odom.pose.pose.position.z=pose.Pos().Z();
      odom.pose.pose.orientation.z=pose.Rot().Z();
      odom.pose.pose.orientation.w=pose.Rot().W();
      odom.twist.twist.linear.x=velocity_;
      odom.twist.twist.angular.z=yaw_rate;
      odom_->publish(odom);
    }
    if (!near_enabled_.load() || t-last_near_<.079999) {return;}
    last_near_=t;
    nav_msgs::msg::OccupancyGrid map;
    map.header.stamp.sec=tick.simTime.sec;
    map.header.stamp.nanosec=tick.simTime.nsec;
    map.header.frame_id="lidar3d/base";
    map.info.width=width;
    map.info.height=height;
    map.info.resolution=res;
    map.info.origin.position.x=x0;
    map.info.origin.position.y=y0;
    map.info.origin.orientation.w=1.;
    map.data.assign(width*height,-1);
    std::array<bool,width*height> blocked{};
    for (int j=0;j<height;++j) {
      for (int i=0;i<width;++i) {
        const int id=j*width+i;
        int ground=0;
        // Two virtual, low-mounted raster heads illuminate the current
        // footprint and the stopping corridor. Each return is a native
        // collision intersection; scene geometry labels are never read.
        const Vec source(i*res+x0<0 ? -.28 : .26,0.,.32);
        for (const auto u : {.25,.75}) {
          for (const auto v : {.25,.75}) {
            const Vec floor(x0+(i+u)*res,y0+(j+v)*res,0.);
            const Vec vector=floor-source;
            const double span=vector.Length();
            const Vec unit=vector/span;
            const Vec origin=pose.Pos()+pose.Rot().RotateVector(source);
            const Vec endpoint=origin+pose.Rot().RotateVector(unit)*(span+.60);
            ray_->SetPoints(origin,endpoint);
            double distance=std::numeric_limits<double>::quiet_NaN();
            std::string entity;
            ray_->GetIntersection(distance,entity);
            if (entity.empty() || !std::isfinite(distance) || distance<=0 || distance>span+.60001) {continue;}
            const Vec hit=source+unit*distance;
            if (std::abs(hit.Z())<=.012) {
              ++ground;
            } else {
              blocked[id]=true;
              const auto xx=static_cast<int>(std::floor((hit.X()-x0)/res));
              const auto yy=static_cast<int>(std::floor((hit.Y()-y0)/res));
              if (xx>=0 && xx<width && yy>=0 && yy<height) {blocked[yy*width+xx]=true;}
            }
          }
        }
        if (ground==4) {map.data[id]=0;}
      }
    }
    for (int k=0;k<width*height;++k) {
      if (blocked[k]) {map.data[k]=100;}
    }
    near_->publish(map);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::RayShapePtr ray_;
  gazebo::event::ConnectionPtr update_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr near_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr commands_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr loss_;
  std::atomic<bool> near_enabled_{true};
  std::mutex mutex_;
  Clock::time_point command_at_;
  double allowed_v_=0.,allowed_w_=0.,velocity_=0.,last_time_=0.,last_near_=-1.,last_pose_=-1.;
};
GZ_REGISTER_MODEL_PLUGIN(NavigationRig)
}
