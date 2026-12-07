#include "delivery_bot_description_publisher/urdf_model.hpp"

#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <system_error>
#include <vector>

#include <tinyxml2.h>

namespace delivery_bot_description_publisher
{

namespace
{

// Splits on whitespace and parses every token as a double. std::from_chars doesn't depend on the locale, unlike
// strtod and streams, so "0.5" parses the same everywhere.
std::optional<std::vector<double>> parse_numbers(const char * text)
{
  std::vector<double> values;
  if (text == nullptr) {
    return values;
  }
  const std::string s(text);
  std::size_t i = 0;
  while (i < s.size()) {
    while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i])) != 0) {
      ++i;
    }
    if (i == s.size()) {
      break;
    }
    std::size_t end = i;
    while (end < s.size() && std::isspace(static_cast<unsigned char>(s[end])) == 0) {
      ++end;
    }
    const char * first = s.data() + i;
    const char * last = s.data() + end;
    if (*first == '+') {  // from_chars rejects a leading '+', which XML writers sometimes emit
      ++first;
    }
    double value = 0.0;
    const auto [ptr, ec] = std::from_chars(first, last, value);
    if (ec != std::errc() || ptr != last || !std::isfinite(value)) {
      return std::nullopt;
    }
    values.push_back(value);
    i = end;
  }
  return values;
}

class Parser
{
public:
  explicit Parser(ParseResult & result)
  : result_(result)
  {
  }

  void parse(const std::string & xml)
  {
    tinyxml2::XMLDocument doc;
    if (doc.Parse(xml.c_str(), xml.size()) != tinyxml2::XML_SUCCESS) {
      error(std::string("XML: ") + (doc.ErrorStr() != nullptr ? doc.ErrorStr() : "parse error"));
      return;
    }
    const tinyxml2::XMLElement * robot = doc.FirstChildElement("robot");
    if (robot == nullptr) {
      error("no <robot> element");
      return;
    }
    const char * name = robot->Attribute("name");
    result_.model.name = name != nullptr ? name : "";

    for (const auto * link = robot->FirstChildElement("link"); link != nullptr;
         link = link->NextSiblingElement("link")) {
      parse_link(*link);
    }
    for (const auto * joint = robot->FirstChildElement("joint"); joint != nullptr;
         joint = joint->NextSiblingElement("joint")) {
      parse_joint(*joint);
    }
    if (result_.ok()) {
      check_tree();
    }
  }

private:
  void error(const std::string & message) { result_.errors.push_back(message); }

  void parse_link(const tinyxml2::XMLElement & element)
  {
    const char * name = element.Attribute("name");
    if (name == nullptr || *name == '\0') {
      error("<link> without a name");
      return;
    }
    if (!link_names_.insert(name).second) {
      error(std::string("link '") + name + "' defined twice");
      return;
    }
    result_.model.links.emplace_back(name);
  }

  // Reads `count` numbers from attribute `attribute` of `element` (absent: `fallback`).
  std::optional<std::vector<double>> numbers(
    const tinyxml2::XMLElement & element, const char * attribute, std::size_t count,
    const std::vector<double> & fallback, const std::string & context)
  {
    const char * text = element.Attribute(attribute);
    if (text == nullptr) {
      return fallback;
    }
    auto values = parse_numbers(text);
    if (!values || values->size() != count) {
      error(context + ": " + attribute + "=\"" + text + "\" is not " + std::to_string(count) + " number(s)");
      return std::nullopt;
    }
    return values;
  }

  void parse_joint(const tinyxml2::XMLElement & element)
  {
    Joint joint;
    const char * name = element.Attribute("name");
    if (name == nullptr || *name == '\0') {
      error("<joint> without a name");
      return;
    }
    joint.name = name;
    const std::string context = "joint '" + joint.name + "'";
    if (!joint_names_.insert(joint.name).second) {
      error(context + " defined twice");
      return;
    }
    if (
      !parse_type(element, context, joint) || !parse_links(element, context, joint) ||
      !parse_origin(element, context, joint) || !parse_axis(element, context, joint) ||
      !parse_limits(element, context, joint)) {
      return;
    }
    if (element.FirstChildElement("mimic") != nullptr) {
      result_.warnings.push_back(context + ": <mimic> is not supported; its position comes from /joint_states");
    }
    result_.model.joints.push_back(joint);
  }

  bool parse_type(const tinyxml2::XMLElement & element, const std::string & context, Joint & joint)
  {
    const char * type = element.Attribute("type");
    const std::string type_name = type != nullptr ? type : "";
    if (type_name == "fixed") {
      joint.type = JointType::kFixed;
    } else if (type_name == "revolute") {
      joint.type = JointType::kRevolute;
    } else if (type_name == "continuous") {
      joint.type = JointType::kContinuous;
    } else if (type_name == "prismatic") {
      joint.type = JointType::kPrismatic;
    } else {
      error(context + ": type '" + type_name + "' is not supported (fixed, revolute, continuous, prismatic)");
      return false;
    }
    return true;
  }

  bool parse_links(const tinyxml2::XMLElement & element, const std::string & context, Joint & joint)
  {
    const auto * parent = element.FirstChildElement("parent");
    const auto * child = element.FirstChildElement("child");
    const char * parent_link = parent != nullptr ? parent->Attribute("link") : nullptr;
    const char * child_link = child != nullptr ? child->Attribute("link") : nullptr;
    if (parent_link == nullptr || child_link == nullptr) {
      error(context + ": needs <parent link=...> and <child link=...>");
      return false;
    }
    joint.parent = parent_link;
    joint.child = child_link;
    bool ok = true;
    if (link_names_.count(joint.parent) == 0) {
      error(context + ": unknown parent link '" + joint.parent + "'");
      ok = false;
    }
    if (link_names_.count(joint.child) == 0) {
      error(context + ": unknown child link '" + joint.child + "'");
      ok = false;
    }
    return ok;
  }

  bool parse_origin(const tinyxml2::XMLElement & element, const std::string & context, Joint & joint)
  {
    const auto * origin = element.FirstChildElement("origin");
    if (origin == nullptr) {
      return true;  // identity
    }
    const auto xyz = numbers(*origin, "xyz", 3, {0.0, 0.0, 0.0}, context);
    const auto rpy = numbers(*origin, "rpy", 3, {0.0, 0.0, 0.0}, context);
    if (!xyz || !rpy) {
      return false;
    }
    joint.origin = Eigen::Isometry3d::Identity();
    joint.origin.translation() = Eigen::Vector3d((*xyz)[0], (*xyz)[1], (*xyz)[2]);
    joint.origin.linear() = rpy_to_rotation((*rpy)[0], (*rpy)[1], (*rpy)[2]);
    return true;
  }

  bool parse_axis(const tinyxml2::XMLElement & element, const std::string & context, Joint & joint)
  {
    const auto * axis = element.FirstChildElement("axis");
    if (!joint.moving() || axis == nullptr) {
      return true;  // fixed joints have no axis; the default is x
    }
    const auto xyz = numbers(*axis, "xyz", 3, {1.0, 0.0, 0.0}, context);
    if (!xyz) {
      return false;
    }
    const Eigen::Vector3d a((*xyz)[0], (*xyz)[1], (*xyz)[2]);
    if (a.norm() < 1e-9) {
      error(context + ": zero axis");
      return false;
    }
    if (std::abs(a.norm() - 1.0) > 1e-6) {
      result_.warnings.push_back(context + ": axis is not unit length, normalised");
    }
    joint.axis = a.normalized();
    return true;
  }

  bool parse_limits(const tinyxml2::XMLElement & element, const std::string & context, Joint & joint)
  {
    const auto * limit = element.FirstChildElement("limit");
    const bool needs_limits = joint.type == JointType::kRevolute || joint.type == JointType::kPrismatic;
    if (needs_limits && limit == nullptr) {
      error(context + ": " + to_string(joint.type) + " joint needs <limit>");
      return false;
    }
    if (limit == nullptr || !joint.moving()) {
      return true;
    }
    const auto lower = numbers(*limit, "lower", 1, {0.0}, context);
    const auto upper = numbers(*limit, "upper", 1, {0.0}, context);
    const auto effort = numbers(*limit, "effort", 1, {0.0}, context);
    const auto velocity = numbers(*limit, "velocity", 1, {0.0}, context);
    if (!lower || !upper || !effort || !velocity) {
      return false;
    }
    if (limit->Attribute("effort") == nullptr || limit->Attribute("velocity") == nullptr) {
      error(context + ": <limit> needs effort and velocity");
      return false;
    }
    const JointLimits limits{(*lower)[0], (*upper)[0], (*effort)[0], (*velocity)[0]};
    if (needs_limits && limits.lower > limits.upper) {
      error(context + ": limit lower > upper");
      return false;
    }
    joint.limits = limits;
    return true;
  }

  // One root, every other link has exactly one parent, and every link is reachable from the root (no cycles).
  void check_tree()
  {
    const Model & model = result_.model;
    if (model.links.empty()) {
      error("no links");
      return;
    }
    std::map<std::string, std::string> parent_of;
    std::map<std::string, std::vector<std::string>> children;
    for (const Joint & joint : model.joints) {
      if (joint.parent == joint.child) {
        error("joint '" + joint.name + "': parent and child are the same link");
        return;
      }
      if (!parent_of.emplace(joint.child, joint.parent).second) {
        error("link '" + joint.child + "' has more than one parent joint");
        return;
      }
      children[joint.parent].push_back(joint.child);
    }
    std::vector<std::string> roots;
    for (const std::string & link : model.links) {
      if (parent_of.count(link) == 0) {
        roots.push_back(link);
      }
    }
    if (roots.size() != 1) {
      std::string list;
      for (const std::string & root : roots) {
        list += (list.empty() ? "" : ", ") + root;
      }
      error("the links don't form one tree: " + std::to_string(roots.size()) + " root(s) (" + list + ")");
      return;
    }
    std::set<std::string> reached{roots.front()};
    std::vector<std::string> stack{roots.front()};
    while (!stack.empty()) {
      const std::string link = stack.back();
      stack.pop_back();
      for (const std::string & child : children[link]) {
        if (reached.insert(child).second) {
          stack.push_back(child);
        }
      }
    }
    if (reached.size() != model.links.size()) {
      error("the joints contain a cycle");
      return;
    }
    result_.model.root = roots.front();
  }

  ParseResult & result_;
  std::set<std::string> link_names_;
  std::set<std::string> joint_names_;
};

}  // namespace

ParseResult parse_urdf(const std::string & xml)
{
  ParseResult result;
  Parser(result).parse(xml);
  return result;
}

Eigen::Matrix3d rpy_to_rotation(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
    .toRotationMatrix();
}

const char * to_string(JointType type)
{
  switch (type) {
    case JointType::kFixed:
      return "fixed";
    case JointType::kRevolute:
      return "revolute";
    case JointType::kContinuous:
      return "continuous";
    case JointType::kPrismatic:
      return "prismatic";
  }
  return "unknown";
}

}  // namespace delivery_bot_description_publisher
