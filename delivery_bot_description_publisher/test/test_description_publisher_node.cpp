// The description_publisher node in-process: the robot's URDF and synthetic /joint_states in, /robot_description,
// /tf_static, /tf and /heartbeat out.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_description_publisher/description_publisher_node.hpp"
#include "delivery_bot_description_publisher/urdf_model.hpp"

namespace
{

namespace dp = delivery_bot_description_publisher;
using delivery_bot_interfaces::msg::Heartbeat;
using sensor_msgs::msg::JointState;
using std_msgs::msg::String;
using tf2_msgs::msg::TFMessage;

constexpr std::int64_t kStart = 100'000'000'000;  // ns
constexpr std::int64_t kDt = 20'000'000;          // ns, 50 Hz like the simulation

std::string urdf_path()
{
  return ament_index_cpp::get_package_share_directory("delivery_bot") + "/urdf/delivery_bot.urdf";
}

std::string read(const std::string & path)
{
  std::ifstream file(path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

const geometry_msgs::msg::TransformStamped * find(const TFMessage & msg, const std::string & child)
{
  for (const auto & t : msg.transforms) {
    if (t.child_frame_id == child) {
      return &t;
    }
  }
  return nullptr;
}

class DescriptionPublisherNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    setenv("ROS_DOMAIN_ID", "145", 1);  // apart from other packages' node tests running at the same time
    setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void start(const std::string & path = urdf_path())
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("urdf_path", path), rclcpp::Parameter("heartbeat_period", 0.05)});
    node_ = std::make_shared<dp::DescriptionPublisherNode>(options);
    feeder_ = std::make_shared<rclcpp::Node>("feeder");
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    description_sub_ = feeder_->create_subscription<String>(
      "/robot_description", latched, [this](const String & msg) { descriptions_.push_back(msg.data); });
    tf_static_sub_ = feeder_->create_subscription<TFMessage>(
      "/tf_static", latched, [this](const TFMessage & msg) { statics_.push_back(msg); });
    tf_sub_ = feeder_->create_subscription<TFMessage>(
      "/tf", rclcpp::QoS(100), [this](const TFMessage & msg) { tfs_.push_back(msg); });
    heartbeat_sub_ = feeder_->create_subscription<Heartbeat>(
      "/heartbeat", 10, [this](const Heartbeat & msg) { heartbeats_.push_back(msg); });
    joint_pub_ = feeder_->create_publisher<JointState>("/joint_states", rclcpp::QoS(50));
    executor_.add_node(node_);
    executor_.add_node(feeder_);
    spin_until([this] { return joint_pub_->get_subscription_count() > 0 || !node_has_subscription_; });
    spin_for(std::chrono::milliseconds(200));  // discovery of the latched topics
  }

  void TearDown() override
  {
    executor_.cancel();
    if (node_) {
      executor_.remove_node(node_);
      executor_.remove_node(feeder_);
    }
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  void spin_until(const std::function<bool()> & done, std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!done() && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  // Every moving joint of the robot at position `q`, plus `extra` names (position 0).
  void publish_joints(std::int64_t stamp_ns, double q, const std::vector<std::string> & extra = {})
  {
    JointState msg;
    msg.header.stamp = rclcpp::Time(stamp_ns);
    for (const char * name :
         {"front_left_suspension_joint", "front_left_steering_joint", "front_left_wheel_joint",
          "rear_left_suspension_joint", "rear_left_wheel_joint", "front_right_suspension_joint",
          "front_right_steering_joint", "front_right_wheel_joint", "rear_right_suspension_joint",
          "rear_right_wheel_joint"}) {
      msg.name.emplace_back(name);
      msg.position.push_back(q);
    }
    for (const std::string & name : extra) {
      msg.name.push_back(name);
      msg.position.push_back(0.0);
    }
    joint_pub_->publish(msg);
  }

  bool latest_heartbeat_contains(std::uint8_t status, const std::string & part) const
  {
    return !heartbeats_.empty() && heartbeats_.back().status == status &&
           heartbeats_.back().detail.find(part) != std::string::npos;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<dp::DescriptionPublisherNode> node_;
  std::shared_ptr<rclcpp::Node> feeder_;
  bool node_has_subscription_{true};
  rclcpp::Subscription<String>::SharedPtr description_sub_;
  rclcpp::Subscription<TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Subscription<TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<Heartbeat>::SharedPtr heartbeat_sub_;
  rclcpp::Publisher<JointState>::SharedPtr joint_pub_;
  std::vector<std::string> descriptions_;
  std::vector<TFMessage> statics_;
  std::vector<TFMessage> tfs_;
  std::vector<Heartbeat> heartbeats_;
};

TEST_F(DescriptionPublisherNodeTest, LatchesTheDescriptionAndEveryFixedJoint)
{
  start();
  spin_until([this] { return !descriptions_.empty() && !statics_.empty(); });
  ASSERT_EQ(descriptions_.size(), 1U);
  EXPECT_EQ(descriptions_.front(), read(urdf_path()));

  ASSERT_EQ(statics_.size(), 1U);
  const TFMessage & statics = statics_.front();
  const dp::ParseResult parsed = dp::parse_urdf(read(urdf_path()));
  std::size_t fixed = 0;
  for (const dp::Joint & j : parsed.model.joints) {
    if (!j.moving()) {
      ++fixed;
      EXPECT_NE(find(statics, j.child), nullptr) << j.child;
    }
  }
  EXPECT_EQ(statics.transforms.size(), fixed);

  const auto * lidar = find(statics, "lidar_link");
  ASSERT_NE(lidar, nullptr);
  EXPECT_EQ(lidar->header.frame_id, "base_link");
  EXPECT_NEAR(lidar->transform.translation.x, 0.4550, 1e-9);
  EXPECT_NEAR(lidar->transform.translation.y, 0.0, 1e-9);
  EXPECT_NEAR(lidar->transform.translation.z, 0.5146, 1e-9);
  EXPECT_NEAR(lidar->transform.rotation.w, 1.0, 1e-9);

  const auto * optical = find(statics, "stereo_left_camera_optical_frame");
  ASSERT_NE(optical, nullptr);
  EXPECT_EQ(optical->header.frame_id, "stereo_left_camera");
  // rpy (-pi/2, 0, -pi/2) is the quaternion (-0.5, 0.5, -0.5, 0.5); the fixed sign makes w positive.
  EXPECT_NEAR(optical->transform.rotation.x, -0.5, 1e-4);
  EXPECT_NEAR(optical->transform.rotation.y, 0.5, 1e-4);
  EXPECT_NEAR(optical->transform.rotation.z, -0.5, 1e-4);
  EXPECT_NEAR(optical->transform.rotation.w, 0.5, 1e-4);

  // Moving joints are not static.
  EXPECT_EQ(find(statics, "front_left_wheel"), nullptr);
  spin_until([this] { return latest_heartbeat_contains(Heartbeat::OK, "waiting for /joint_states"); });
  EXPECT_TRUE(latest_heartbeat_contains(Heartbeat::OK, "waiting for /joint_states"));
}

TEST_F(DescriptionPublisherNodeTest, EveryJointStatesMessageGivesOneTfWithItsStamp)
{
  start();
  constexpr int kMessages = 5;
  for (int i = 0; i < kMessages; ++i) {
    publish_joints(kStart + i * kDt, 0.02 * i);  // within every limit (suspension: 0.14 rad)
    spin_for(std::chrono::milliseconds(20));
  }
  spin_until([this] { return tfs_.size() >= kMessages; });
  ASSERT_EQ(tfs_.size(), static_cast<std::size_t>(kMessages));
  for (int i = 0; i < kMessages; ++i) {
    const TFMessage & tf = tfs_[i];
    EXPECT_EQ(tf.transforms.size(), 10U);  // the moving joints, in URDF order
    for (const auto & t : tf.transforms) {
      EXPECT_EQ(rclcpp::Time(t.header.stamp).nanoseconds(), kStart + i * kDt);
    }
    EXPECT_EQ(tf.transforms.front().child_frame_id, "front_left_arm");
    // The wheel turns about its y axis by q: quaternion (0, sin(q/2), 0, cos(q/2)) at its fixed offset.
    const auto * wheel = find(tf, "front_left_wheel");
    ASSERT_NE(wheel, nullptr);
    EXPECT_EQ(wheel->header.frame_id, "front_left_steering");
    const double q = 0.02 * i;
    EXPECT_NEAR(wheel->transform.rotation.y, std::sin(q / 2.0), 1e-9);
    EXPECT_NEAR(wheel->transform.rotation.w, std::cos(q / 2.0), 1e-9);
    EXPECT_NEAR(wheel->transform.translation.x, -0.0200, 1e-9);
    EXPECT_NEAR(wheel->transform.translation.y, 0.0445, 1e-9);
  }
  spin_until([this] { return latest_heartbeat_contains(Heartbeat::OK, "/tf messages"); });
  EXPECT_TRUE(latest_heartbeat_contains(Heartbeat::OK, "10 moving"));
}

TEST_F(DescriptionPublisherNodeTest, PartialMessagesPublishOnlyTheirJoints)
{
  start();
  JointState msg;
  msg.header.stamp = rclcpp::Time(kStart);
  msg.name = {"front_right_steering_joint"};
  msg.position = {0.2};
  joint_pub_->publish(msg);
  JointState velocities_only;  // no positions: nothing to publish
  velocities_only.header.stamp = rclcpp::Time(kStart + kDt);
  velocities_only.name = {"front_left_wheel_joint"};
  velocities_only.velocity = {3.0};
  joint_pub_->publish(velocities_only);
  spin_until([this] { return latest_heartbeat_contains(Heartbeat::OK, "no position yet"); });
  ASSERT_EQ(tfs_.size(), 1U);
  ASSERT_EQ(tfs_.front().transforms.size(), 1U);
  EXPECT_EQ(tfs_.front().transforms.front().child_frame_id, "front_right_steering");
  EXPECT_TRUE(latest_heartbeat_contains(Heartbeat::OK, "front_left_wheel_joint"));
}

TEST_F(DescriptionPublisherNodeTest, UnknownJointsAndOutOfLimitPositionsWarn)
{
  start();
  publish_joints(kStart, 0.0, {"tail_joint"});
  spin_until([this] { return latest_heartbeat_contains(Heartbeat::WARN, "tail_joint"); });
  EXPECT_TRUE(latest_heartbeat_contains(Heartbeat::WARN, "doesn't move: tail_joint"));
  EXPECT_EQ(tfs_.size(), 1U);  // the known joints are still published

  heartbeats_.clear();
  publish_joints(kStart + kDt, 1.0);  // the suspension and steering limits are below 0.5 rad
  spin_until([this] { return latest_heartbeat_contains(Heartbeat::WARN, "outside the URDF limits"); });
  EXPECT_TRUE(latest_heartbeat_contains(Heartbeat::WARN, "front_left_steering_joint"));
  EXPECT_FALSE(latest_heartbeat_contains(Heartbeat::WARN, "front_left_wheel_joint"));  // continuous: no limits
}

TEST_F(DescriptionPublisherNodeTest, UnreadableUrdfIsAnErrorAndPublishesNothing)
{
  node_has_subscription_ = false;
  start("/nonexistent/robot.urdf");
  spin_until([this] { return latest_heartbeat_contains(Heartbeat::ERROR, "can't read /nonexistent/robot.urdf"); });
  EXPECT_TRUE(latest_heartbeat_contains(Heartbeat::ERROR, "can't read"));
  EXPECT_TRUE(descriptions_.empty());
  EXPECT_TRUE(statics_.empty());
  EXPECT_EQ(joint_pub_->get_subscription_count(), 0U);
}

}  // namespace
