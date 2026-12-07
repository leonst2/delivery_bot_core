// URDF parsing: the robot's own URDF, the supported joint types and every validation error.

#include <algorithm>
#include <fstream>
#include <iterator>
#include <string>

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "delivery_bot_description_publisher/urdf_model.hpp"

namespace dp = delivery_bot_description_publisher;

namespace
{

std::string robot_urdf()
{
  const std::string path = ament_index_cpp::get_package_share_directory("delivery_bot") + "/urdf/delivery_bot.urdf";
  std::ifstream file(path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

// A robot `a` -> `b` (-> `c`) with the given joint XML for a -> b.
std::string urdf(const std::string & joints, const std::string & extra_links = "")
{
  return "<?xml version='1.0'?><robot name='r'><link name='a'><inertial><mass value='5'/></inertial></link>"
         "<link name='b'/>" +
         extra_links + joints + "</robot>";
}

std::string joint(const std::string & type, const std::string & body, const std::string & name = "j")
{
  return "<joint name='" + name + "' type='" + type + "'><parent link='a'/><child link='b'/>" + body + "</joint>";
}

bool has_error(const dp::ParseResult & result, const std::string & part)
{
  return std::any_of(result.errors.begin(), result.errors.end(), [&](const std::string & e) {
    return e.find(part) != std::string::npos;
  });
}

const dp::Joint * find(const dp::Model & model, const std::string & name)
{
  const auto it =
    std::find_if(model.joints.begin(), model.joints.end(), [&](const dp::Joint & j) { return j.name == name; });
  return it == model.joints.end() ? nullptr : &*it;
}

}  // namespace

TEST(UrdfModel, RobotUrdfParsesWithoutErrorsOrWarnings)
{
  const dp::ParseResult result = dp::parse_urdf(robot_urdf());
  EXPECT_TRUE(result.errors.empty()) << result.errors.front();
  // In particular no warning about the root link's inertia (KDL warns about it; the TF tree doesn't need it).
  EXPECT_TRUE(result.warnings.empty());
  const dp::Model & model = result.model;
  EXPECT_EQ(model.name, "delivery_bot");
  EXPECT_EQ(model.root, "base_link");
  EXPECT_EQ(model.links.size(), model.joints.size() + 1);

  int fixed = 0;
  int revolute = 0;
  int continuous = 0;
  for (const dp::Joint & j : model.joints) {
    fixed += j.type == dp::JointType::kFixed ? 1 : 0;
    revolute += j.type == dp::JointType::kRevolute ? 1 : 0;
    continuous += j.type == dp::JointType::kContinuous ? 1 : 0;
  }
  EXPECT_EQ(revolute, 6);    // 4 suspension + 2 steering
  EXPECT_EQ(continuous, 4);  // wheels
  EXPECT_GT(fixed, 0);

  for (const char * frame :
       {"lidar_link", "stereo_camera_link", "stereo_left_camera", "stereo_left_camera_optical_frame",
        "stereo_right_camera", "stereo_right_camera_optical_frame"}) {
    EXPECT_NE(std::find(model.links.begin(), model.links.end(), frame), model.links.end()) << frame;
  }
  const dp::Joint * steering = find(model, "front_left_steering_joint");
  ASSERT_NE(steering, nullptr);
  ASSERT_TRUE(steering->limits.has_value());
  const dp::JointLimits limits = steering->limits.value_or(dp::JointLimits{});
  EXPECT_DOUBLE_EQ(limits.lower, -0.349);
  EXPECT_DOUBLE_EQ(limits.upper, 0.454);
  EXPECT_DOUBLE_EQ(limits.effort, 5.9);
  EXPECT_DOUBLE_EQ(limits.velocity, 7.0);
  EXPECT_TRUE(steering->axis.isApprox(Eigen::Vector3d::UnitZ()));
}

TEST(UrdfModel, SupportedJointTypes)
{
  const std::string limit = "<limit lower='-1' upper='2' effort='3' velocity='4'/>";
  for (const auto & [type, expected] :
       {std::pair{"fixed", dp::JointType::kFixed}, std::pair{"revolute", dp::JointType::kRevolute},
        std::pair{"continuous", dp::JointType::kContinuous}, std::pair{"prismatic", dp::JointType::kPrismatic}}) {
    const dp::ParseResult result = dp::parse_urdf(urdf(joint(type, limit)));
    ASSERT_TRUE(result.ok()) << type << ": " << result.errors.front();
    ASSERT_EQ(result.model.joints.size(), 1U);
    EXPECT_EQ(result.model.joints[0].type, expected);
    EXPECT_STREQ(dp::to_string(result.model.joints[0].type), type);
    EXPECT_EQ(result.model.root, "a");
  }
}

TEST(UrdfModel, DefaultsAndOptionalParts)
{
  // No origin, no axis, continuous without <limit>.
  const dp::ParseResult result = dp::parse_urdf(urdf(joint("continuous", "")));
  ASSERT_TRUE(result.ok());
  const dp::Joint & j = result.model.joints[0];
  EXPECT_TRUE(j.origin.isApprox(Eigen::Isometry3d::Identity()));
  EXPECT_TRUE(j.axis.isApprox(Eigen::Vector3d::UnitX()));
  EXPECT_FALSE(j.limits.has_value());
  EXPECT_TRUE(j.moving());

  // Origin with only xyz, a leading '+', extra whitespace.
  const dp::ParseResult partial = dp::parse_urdf(urdf(joint("fixed", "<origin xyz='  +1  2\t3 '/>")));
  ASSERT_TRUE(partial.ok()) << partial.errors.front();
  EXPECT_TRUE(partial.model.joints[0].origin.translation().isApprox(Eigen::Vector3d(1, 2, 3)));
  EXPECT_TRUE(partial.model.joints[0].origin.linear().isApprox(Eigen::Matrix3d::Identity()));
}

TEST(UrdfModel, NonUnitAxisIsNormalisedWithAWarning)
{
  const dp::ParseResult result = dp::parse_urdf(urdf(joint("continuous", "<axis xyz='0 3 4'/>")));
  ASSERT_TRUE(result.ok());
  EXPECT_EQ(result.warnings.size(), 1U);
  EXPECT_TRUE(result.model.joints[0].axis.isApprox(Eigen::Vector3d(0, 0.6, 0.8)));
}

TEST(UrdfModel, RejectsBrokenDocuments)
{
  const std::string limit = "<limit lower='0' upper='1' effort='1' velocity='1'/>";
  EXPECT_TRUE(has_error(dp::parse_urdf("<robot"), "XML"));
  EXPECT_TRUE(has_error(dp::parse_urdf("<notarobot/>"), "no <robot>"));
  EXPECT_TRUE(has_error(dp::parse_urdf("<robot name='r'/>"), "no links"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("floating", ""))), "not supported"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("planar", ""))), "not supported"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("revolute", ""))), "needs <limit>"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("prismatic", ""))), "needs <limit>"));
  EXPECT_TRUE(has_error(
    dp::parse_urdf(urdf(joint("revolute", "<limit lower='1' upper='0' effort='1' velocity='1'/>"))), "lower > upper"));
  EXPECT_TRUE(
    has_error(dp::parse_urdf(urdf(joint("revolute", "<limit lower='0' upper='1'/>"))), "effort and velocity"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("revolute", limit + "<axis xyz='0 0 0'/>"))), "zero axis"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("fixed", "<origin xyz='1 2'/>"))), "not 3 number"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("fixed", "<origin rpy='0 x 0'/>"))), "not 3 number"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("fixed", "<origin xyz='0 nan 0'/>"))), "not 3 number"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("fixed", "<origin xyz='0 1e999 0'/>"))), "not 3 number"));
  EXPECT_TRUE(has_error(
    dp::parse_urdf(urdf("<joint name='j' type='fixed'><parent link='a'/><child link='x'/></joint>")),
    "unknown child link"));
  EXPECT_TRUE(has_error(
    dp::parse_urdf(urdf("<joint name='j' type='fixed'><parent link='x'/><child link='b'/></joint>")),
    "unknown parent link"));
  EXPECT_TRUE(
    has_error(dp::parse_urdf(urdf("<joint name='j' type='fixed'><parent link='a'/></joint>")), "needs <parent"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf("<joint type='fixed'/>")), "without a name"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("fixed", "") + joint("fixed", ""))), "defined twice"));
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf("", "<link name='a'/>")), "defined twice"));
}

TEST(UrdfModel, RejectsAnythingButOneTree)
{
  // Two roots: c is not connected.
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(joint("fixed", ""), "<link name='c'/>")), "2 root(s)"));
  // b has two parents.
  const std::string second_parent = "<joint name='k' type='fixed'><parent link='c'/><child link='b'/></joint>";
  EXPECT_TRUE(
    has_error(dp::parse_urdf(urdf(joint("fixed", "") + second_parent, "<link name='c'/>")), "more than one parent"));
  // a -> b -> c -> b would need two parents for b; a cycle without a second parent: b -> c -> b, a alone.
  const std::string cycle =
    "<joint name='k' type='fixed'><parent link='b'/><child link='c'/></joint>"
    "<joint name='l' type='fixed'><parent link='c'/><child link='b'/></joint>";
  EXPECT_TRUE(has_error(dp::parse_urdf(urdf(cycle, "<link name='c'/>")), "cycle"));
  // A link as its own parent.
  EXPECT_TRUE(has_error(
    dp::parse_urdf(urdf("<joint name='j' type='fixed'><parent link='b'/><child link='b'/></joint>")), "same link"));
}

TEST(UrdfModel, IgnoresVisualCollisionAndInertial)
{
  const std::string link_with_everything =
    "<link name='c'><inertial><origin xyz='1 2 3'/><mass value='1'/><inertia ixx='1' ixy='0' ixz='0' "
    "iyy='1' iyz='0' izz='1'/></inertial><visual><geometry><mesh filename='package://x/y.stl'/></geometry>"
    "</visual><collision><geometry><box size='1 1 1'/></geometry></collision></link>";
  const std::string joints =
    joint("fixed", "") + "<joint name='k' type='fixed'><parent link='b'/><child link='c'/></joint>";
  const dp::ParseResult result = dp::parse_urdf(urdf(joints, link_with_everything));
  EXPECT_TRUE(result.ok());
  EXPECT_TRUE(result.warnings.empty());
}

TEST(UrdfModel, MimicIsAWarning)
{
  const dp::ParseResult result = dp::parse_urdf(urdf(joint("continuous", "<mimic joint='x'/>")));
  EXPECT_TRUE(result.ok());
  EXPECT_EQ(result.warnings.size(), 1U);
}
