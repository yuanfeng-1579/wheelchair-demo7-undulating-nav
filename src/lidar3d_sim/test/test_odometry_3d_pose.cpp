#include <cmath>

#include "odometry_3d_pose.hpp"

int main() {
  const ignition::math::Pose3d world(18.0, -0.35, 0.58, 0.11, -0.13, 1.25);
  const auto split = lidar3d_sim::SplitOdometryPose(world);
  const auto rolled = split.planar.Pos() + split.planar.Rot().RotateVector(split.residual.Pos());
  const auto rotation = split.planar.Rot() * split.residual.Rot();
  if (split.planar.Pos().Z() != 0.0 || split.planar.Rot().Roll() != 0.0 || split.planar.Rot().Pitch() != 0.0)
    return 1;
  if (split.residual.Pos().X() != 0.0 || split.residual.Pos().Y() != 0.0 || std::abs(split.residual.Rot().Yaw()) > 1e-12)
    return 2;
  if (!rolled.Equal(world.Pos(), 1e-12) || !rotation.Equal(world.Rot(), 1e-12))
    return 3;
  return 0;
}
