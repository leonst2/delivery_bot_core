#include "delivery_bot_description_publisher/kinematics.hpp"

#include <cmath>

namespace delivery_bot_description_publisher
{

Eigen::Isometry3d joint_transform(const Joint & joint, double q)
{
  Eigen::Isometry3d motion = Eigen::Isometry3d::Identity();
  switch (joint.type) {
    case JointType::kFixed:
      break;
    case JointType::kRevolute:
    case JointType::kContinuous:
      motion.linear() = Eigen::AngleAxisd(q, joint.axis).toRotationMatrix();
      break;
    case JointType::kPrismatic:
      motion.translation() = q * joint.axis;
      break;
  }
  return joint.origin * motion;
}

bool outside_limits(const Joint & joint, double q, double tolerance)
{
  if (joint.type != JointType::kRevolute && joint.type != JointType::kPrismatic) {
    return false;
  }
  if (!joint.limits) {
    return false;
  }
  return q < joint.limits->lower - tolerance || q > joint.limits->upper + tolerance;
}

TranslationQuaternion decompose(const Eigen::Isometry3d & transform)
{
  TranslationQuaternion result;
  result.translation = transform.translation();
  Eigen::Quaterniond q(transform.linear());
  q.normalize();
  // The first component that isn't zero up to rounding decides (a computed half turn has |w| ~ 1e-17, not 0).
  constexpr double kZero = 1e-12;
  double sign_source = q.z();
  for (const double c : {q.w(), q.x(), q.y()}) {
    if (std::abs(c) > kZero) {
      sign_source = c;
      break;
    }
  }
  if (sign_source < 0.0) {
    q.coeffs() = -q.coeffs();
  }
  result.rotation = q;
  return result;
}

}  // namespace delivery_bot_description_publisher
