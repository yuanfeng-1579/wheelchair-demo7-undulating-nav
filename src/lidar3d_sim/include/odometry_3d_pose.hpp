#pragma once

#include <ignition/math/Pose3.hh>

namespace lidar3d_sim {
struct OdometryPoseSplit {
  ignition::math::Pose3d planar;
  ignition::math::Pose3d residual;
};

inline OdometryPoseSplit SplitOdometryPose(const ignition::math::Pose3d& world) {
  const auto euler = world.Rot().Euler();
  return {{world.Pos().X(), world.Pos().Y(), 0.0, 0.0, 0.0, euler.Z()},
          {0.0, 0.0, world.Pos().Z(), euler.X(), euler.Y(), 0.0}};
}
}
