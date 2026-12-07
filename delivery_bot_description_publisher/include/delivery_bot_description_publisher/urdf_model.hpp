// The subset of URDF that the description publisher needs: the kinematic tree (links, joints with origin, axis and
// limits). Parsed with tinyxml2; no ROS types, so it is unit-testable on its own (delivery_bot_core#5).
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace delivery_bot_description_publisher
{

enum class JointType : std::uint8_t {
  kFixed,
  kRevolute,
  kContinuous,
  kPrismatic,
};

struct JointLimits
{
  double lower{0.0};     // rad or m
  double upper{0.0};     // rad or m
  double effort{0.0};    // N·m or N
  double velocity{0.0};  // rad/s or m/s
};

struct Joint
{
  std::string name;
  JointType type{JointType::kFixed};
  std::string parent;  // parent link
  std::string child;   // child link
  // Child frame in the parent frame at position 0: xyz, then rpy as fixed-axis roll-pitch-yaw (R = Rz·Ry·Rx).
  Eigen::Isometry3d origin{Eigen::Isometry3d::Identity()};
  Eigen::Vector3d axis{Eigen::Vector3d::UnitX()};  // unit length, in the child (= joint) frame
  std::optional<JointLimits> limits;               // always set for revolute and prismatic joints

  [[nodiscard]] bool moving() const { return type != JointType::kFixed; }
};

struct Model
{
  std::string name;
  std::string root;                // the one link without a parent
  std::vector<std::string> links;  // in file order
  std::vector<Joint> joints;       // in file order
};

struct ParseResult
{
  Model model;
  std::vector<std::string> errors;    // non-empty: the model is unusable
  std::vector<std::string> warnings;  // usable, but something looks off

  [[nodiscard]] bool ok() const { return errors.empty(); }
};

// Parses a URDF document. Supports fixed, revolute, continuous and prismatic joints; floating and planar joints,
// broken numbers, unknown links and anything that isn't a tree with one root are errors. <inertial>, <visual>,
// <collision>, <material>, <transmission> and <gazebo> are ignored: the TF tree doesn't depend on them.
ParseResult parse_urdf(const std::string & xml);

// Rotation of a URDF rpy triple (fixed axes: roll about x, then pitch about y, then yaw about z).
Eigen::Matrix3d rpy_to_rotation(double roll, double pitch, double yaw);

const char * to_string(JointType type);

}  // namespace delivery_bot_description_publisher
