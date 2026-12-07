// Joint transforms against hand-computed values (card acceptance: 5 joints, one with non-zero rpy, within 1e-6).

#include <cmath>
#include <fstream>
#include <iterator>
#include <string>

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "delivery_bot_description_publisher/kinematics.hpp"
#include "delivery_bot_description_publisher/urdf_model.hpp"

namespace dp = delivery_bot_description_publisher;

namespace
{

constexpr double kTol = 1e-6;

dp::Model robot()
{
  const std::string path = ament_index_cpp::get_package_share_directory("delivery_bot") + "/urdf/delivery_bot.urdf";
  std::ifstream file(path);
  const std::string xml{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
  const dp::ParseResult result = dp::parse_urdf(xml);
  EXPECT_TRUE(result.ok());
  return result.model;
}

const dp::Joint & joint(const dp::Model & model, const std::string & name)
{
  for (const dp::Joint & j : model.joints) {
    if (j.name == name) {
      return j;
    }
  }
  ADD_FAILURE() << "no joint " << name;
  return model.joints.front();
}

void expect_transform(
  const Eigen::Isometry3d & actual, const Eigen::Matrix3d & rotation, const Eigen::Vector3d & translation)
{
  for (int r = 0; r < 3; ++r) {
    EXPECT_NEAR(actual.translation()(r), translation(r), kTol) << "translation " << r;
    for (int c = 0; c < 3; ++c) {
      EXPECT_NEAR(actual.linear()(r, c), rotation(r, c), kTol) << "rotation " << r << "," << c;
    }
  }
}

Eigen::Matrix3d about_y(double a)
{
  Eigen::Matrix3d m;
  m << std::cos(a), 0.0, std::sin(a), 0.0, 1.0, 0.0, -std::sin(a), 0.0, std::cos(a);
  return m;
}

Eigen::Matrix3d about_z(double a)
{
  Eigen::Matrix3d m;
  m << std::cos(a), -std::sin(a), 0.0, std::sin(a), std::cos(a), 0.0, 0.0, 0.0, 1.0;
  return m;
}

}  // namespace

TEST(Kinematics, SuspensionRevoluteAboutY)
{
  const dp::Model model = robot();
  // origin xyz="0.2950 0.1397 0.1759" rpy="0 0 0", axis 0 1 0.
  expect_transform(
    dp::joint_transform(joint(model, "front_left_suspension_joint"), 0.1), about_y(0.1),
    Eigen::Vector3d(0.2950, 0.1397, 0.1759));
}

TEST(Kinematics, SteeringRevoluteAboutZ)
{
  const dp::Model model = robot();
  // origin xyz="0.2150 0.0583 -0.0909", axis 0 0 1.
  expect_transform(
    dp::joint_transform(joint(model, "front_left_steering_joint"), -0.3), about_z(-0.3),
    Eigen::Vector3d(0.2150, 0.0583, -0.0909));
}

TEST(Kinematics, WheelContinuousAboutY)
{
  const dp::Model model = robot();
  // origin xyz="-0.0200 0.0445 0.0000", axis 0 1 0; continuous, so beyond a full turn too.
  const dp::Joint wheel = joint(model, "front_left_wheel_joint");
  expect_transform(dp::joint_transform(wheel, 2.0), about_y(2.0), Eigen::Vector3d(-0.0200, 0.0445, 0.0));
  expect_transform(dp::joint_transform(wheel, 2.0 + 2.0 * M_PI), about_y(2.0), Eigen::Vector3d(-0.0200, 0.0445, 0.0));
}

TEST(Kinematics, OpticalFrameWithNonZeroRpy)
{
  const dp::Model model = robot();
  // origin xyz="0 0 0" rpy="-1.5708 0 -1.5708": R = Rz(yaw) Rx(roll) with c = cos(1.5708), s = sin(1.5708):
  //   Rz(-a) = [c s 0; -s c 0; 0 0 1], Rx(-a) = [1 0 0; 0 c s; 0 -s c]
  //   Rz(-a) Rx(-a) = [c, s c, s s; -s, c c, c s; 0, -s, c]
  const double c = std::cos(1.5708);
  const double s = std::sin(1.5708);
  Eigen::Matrix3d expected;
  expected << c, s * c, s * s, -s, c * c, c * s, 0.0, -s, c;
  const Eigen::Isometry3d t = dp::joint_transform(joint(model, "stereo_left_camera_optical_joint"));
  expect_transform(t, expected, Eigen::Vector3d::Zero());
  // The optical convention, to the 1.5708 rounding: z forward = body x, x right = body -y, y down = body -z.
  EXPECT_TRUE(t.linear().col(2).isApprox(Eigen::Vector3d::UnitX(), 1e-4));
  EXPECT_TRUE(t.linear().col(0).isApprox(-Eigen::Vector3d::UnitY(), 1e-4));
  EXPECT_TRUE(t.linear().col(1).isApprox(-Eigen::Vector3d::UnitZ(), 1e-4));
}

TEST(Kinematics, PrismaticAlongATiltedAxis)
{
  dp::Joint j;
  j.type = dp::JointType::kPrismatic;
  j.origin.translation() = Eigen::Vector3d(1.0, 2.0, 3.0);
  j.origin.linear() = dp::rpy_to_rotation(0.0, 0.0, M_PI / 2.0);
  j.axis = Eigen::Vector3d(1.0, 1.0, 0.0).normalized();
  j.limits = dp::JointLimits{0.0, 1.0, 10.0, 1.0};
  // origin · translate(0.5 · axis): the offset (0.3536, 0.3536, 0) rotated 90 deg about z is (-0.3536, 0.3536, 0).
  const double h = 0.5 / std::sqrt(2.0);
  expect_transform(dp::joint_transform(j, 0.5), about_z(M_PI / 2.0), Eigen::Vector3d(1.0 - h, 2.0 + h, 3.0));
}

TEST(Kinematics, FixedJointIgnoresThePosition)
{
  const dp::Model model = robot();
  const dp::Joint lidar = joint(model, "lidar_link_joint");
  expect_transform(dp::joint_transform(lidar, 5.0), Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.4550, 0.0, 0.5146));
}

TEST(Kinematics, RpyMatchesFixedAxisComposition)
{
  for (const auto & rpy : {Eigen::Vector3d(0.3, -0.7, 2.1), Eigen::Vector3d(-1.2, 0.4, -2.9)}) {
    const Eigen::Matrix3d r = dp::rpy_to_rotation(rpy.x(), rpy.y(), rpy.z());
    const Eigen::Matrix3d expected =
      about_z(rpy.z()) * about_y(rpy.y()) * Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()).toRotationMatrix();
    EXPECT_TRUE(r.isApprox(expected, 1e-12));
    // And back: Eigen's ZYX Euler angles of R are (yaw, pitch, roll).
    const Eigen::Vector3d ypr = r.eulerAngles(2, 1, 0);
    EXPECT_TRUE(dp::rpy_to_rotation(ypr.z(), ypr.y(), ypr.x()).isApprox(r, 1e-12));
  }
}

TEST(Kinematics, OutsideLimitsOnlyForBoundedJoints)
{
  dp::Joint j;
  j.type = dp::JointType::kRevolute;
  j.limits = dp::JointLimits{-0.5, 0.5, 1.0, 1.0};
  EXPECT_FALSE(dp::outside_limits(j, 0.5));
  EXPECT_FALSE(dp::outside_limits(j, 0.5 + 1e-7));
  EXPECT_TRUE(dp::outside_limits(j, 0.51));
  EXPECT_TRUE(dp::outside_limits(j, -0.51));
  j.type = dp::JointType::kContinuous;
  EXPECT_FALSE(dp::outside_limits(j, 100.0));
  j.type = dp::JointType::kFixed;
  EXPECT_FALSE(dp::outside_limits(j, 100.0));
}

TEST(Kinematics, QuaternionSignIsFixed)
{
  // A rotation of 2 rad and the same rotation written as -2 rad about the reversed axis (q and -q).
  const Eigen::Isometry3d a(Eigen::AngleAxisd(2.0, Eigen::Vector3d::UnitY()));
  const Eigen::Isometry3d b(Eigen::AngleAxisd(-2.0, -Eigen::Vector3d::UnitY()));
  const dp::TranslationQuaternion qa = dp::decompose(a);
  const dp::TranslationQuaternion qb = dp::decompose(b);
  EXPECT_GE(qa.rotation.w(), 0.0);
  EXPECT_NEAR(qa.rotation.norm(), 1.0, 1e-12);
  EXPECT_TRUE(qa.rotation.coeffs().isApprox(qb.rotation.coeffs(), 1e-12));
  // A half turn (w == 0): the first non-zero component is positive.
  const dp::TranslationQuaternion half =
    dp::decompose(Eigen::Isometry3d(Eigen::AngleAxisd(M_PI, -Eigen::Vector3d::UnitZ())));
  EXPECT_NEAR(half.rotation.w(), 0.0, 1e-12);
  EXPECT_GT(half.rotation.z(), 0.0);
}
