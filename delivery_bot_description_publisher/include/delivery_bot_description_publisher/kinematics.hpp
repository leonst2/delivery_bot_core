// Joint transforms of the URDF model (delivery_bot_core#5). No ROS types.
#pragma once

#include <Eigen/Geometry>

#include "delivery_bot_description_publisher/urdf_model.hpp"

namespace delivery_bot_description_publisher
{

// Child frame in the parent frame at joint position `q` (rad for revolute and continuous joints, m for prismatic
// ones): origin · motion(q), where the motion is a rotation by q about the axis or a translation by q along it.
// `q` is not clamped to the limits; fixed joints ignore it.
Eigen::Isometry3d joint_transform(const Joint & joint, double q = 0.0);

// True when `q` lies outside the joint's limits (revolute and prismatic joints only; continuous and fixed joints have
// none). `tolerance` absorbs encoder quantisation and solver jitter.
bool outside_limits(const Joint & joint, double q, double tolerance = 1e-6);

// A transform as translation + unit quaternion. The quaternion's sign is fixed (the first of w, x, y, z that isn't zero up
// to 1e-12 is positive), so the same transform always gives the same numbers.
struct TranslationQuaternion
{
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

TranslationQuaternion decompose(const Eigen::Isometry3d & transform);

}  // namespace delivery_bot_description_publisher
