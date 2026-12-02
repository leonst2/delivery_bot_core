// The side_vision node in-process: synthetic images, camera_info, /tf_static and /grid_step/state in,
// /perception/side_points out.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <delivery_bot_interfaces/msg/grid_step_state.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_side_vision/side_vision_node.hpp"
#include "synthetic.hpp"

namespace
{

using delivery_bot_interfaces::msg::GridStepState;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;
using tf2_msgs::msg::TFMessage;

constexpr std::int64_t kStart = 100'000'000'000;  // ns
constexpr std::int64_t kDt = 100'000'000;         // ns, 10 Hz

class SideVisionNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    setenv("ROS_DOMAIN_ID", "133", 1);  // apart from other packages' node tests running at the same time
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void start(bool require_halted, bool with_info = true, const std::vector<std::string> & cameras = {"left", "right"})
  {
    // Intra-process: 0.7 MB images over best-effort DDS could be dropped in a busy test run.
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.parameter_overrides(
      {rclcpp::Parameter("require_halted", require_halted), rclcpp::Parameter("cameras", cameras)});
    node_ = std::make_shared<delivery_bot_side_vision::SideVisionNode>(options);
    feeder_ = std::make_shared<rclcpp::Node>("feeder", rclcpp::NodeOptions().use_intra_process_comms(true));
    for (const std::string side : {"left", "right"}) {
      image_pubs_.push_back(feeder_->create_publisher<Image>("/mono/" + side + "/image_raw", rclcpp::SensorDataQoS()));
      info_pubs_.push_back(
        feeder_->create_publisher<CameraInfo>("/mono/" + side + "/camera_info", rclcpp::SensorDataQoS()));
    }
    tf_pub_ = feeder_->create_publisher<TFMessage>("/tf_static", rclcpp::QoS(100).reliable().transient_local());
    state_pub_ =
      feeder_->create_publisher<GridStepState>("/grid_step/state", rclcpp::QoS(1).reliable().transient_local());
    cloud_sub_ = feeder_->create_subscription<PointCloud2>(
      "/perception/side_points", rclcpp::SensorDataQoS(), [this](const PointCloud2 & msg) { clouds_.push_back(msg); });
    executor_.add_node(node_);
    executor_.add_node(feeder_);
    with_info_ = with_info;
    publish_tf();
    spin_for(std::chrono::milliseconds(300));  // discovery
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

  static geometry_msgs::msg::TransformStamped transform(
    const std::string & parent, const std::string & child, const Eigen::Isometry3d & pose)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = parent;
    t.child_frame_id = child;
    t.transform.translation.x = pose.translation().x();
    t.transform.translation.y = pose.translation().y();
    t.transform.translation.z = pose.translation().z();
    const Eigen::Quaterniond q(pose.linear());
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
    return t;
  }

  void publish_tf()
  {
    using synthetic::urdf_pose;
    const auto optical = urdf_pose(0.0, 0.0, 0.0, -M_PI / 2, 0.0, -M_PI / 2);
    TFMessage msg;
    msg.transforms = {
      transform("base_link", "mono_left_camera", urdf_pose(0.5326, 0.1575, 0.4180, 0.0, 0.0, 0.3787)),
      transform("mono_left_camera", "mono_left_camera_optical_frame", optical),
      transform("base_link", "mono_right_camera", urdf_pose(0.5326, -0.1575, 0.4180, 0.0, 0.0, -0.3787)),
      transform("mono_right_camera", "mono_right_camera_optical_frame", optical)};
    tf_pub_->publish(msg);
  }

  void publish_state(std::uint8_t state, std::int64_t stamp)
  {
    GridStepState msg;
    msg.header.stamp = rclcpp::Time(stamp, RCL_ROS_TIME);
    msg.state = state;
    state_pub_->publish(msg);
    spin_for(std::chrono::milliseconds(50));
  }

  static Image image(const cv::Mat & frame, const std::string & side, std::int64_t stamp)
  {
    Image msg;
    msg.header.stamp = rclcpp::Time(stamp, RCL_ROS_TIME);
    msg.header.frame_id = "mono_" + side + "_camera_optical_frame";
    msg.height = static_cast<std::uint32_t>(frame.rows);
    msg.width = static_cast<std::uint32_t>(frame.cols);
    msg.encoding = "rgb8";
    msg.step = static_cast<std::uint32_t>(frame.cols * 3);
    msg.data.resize(static_cast<std::size_t>(msg.step) * msg.height);
    std::memcpy(msg.data.data(), frame.data, msg.data.size());
    return msg;
  }

  // Frame i of both cameras: the mover only in the left camera's scene.
  void publish_frames(int i, std::int64_t stamp, bool right = true)
  {
    if (with_info_) {
      for (const auto & pub : info_pubs_) {
        CameraInfo info;
        const auto k = synthetic::camera_model().camera_matrix;
        info.k = {k(0, 0), k(0, 1), k(0, 2), k(1, 0), k(1, 1), k(1, 2), k(2, 0), k(2, 1), k(2, 2)};
        info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
        pub->publish(info);
      }
    }
    const double t = i * 0.1;
    image_pubs_[0]->publish(image(left_.frame(t, {mover_}), "left", stamp));
    if (right) {
      image_pubs_[1]->publish(image(right_.frame(t, {}), "right", stamp));
    }
    spin_for(std::chrono::milliseconds(60));
  }

  synthetic::Mover mover_{synthetic::ground_point(5.0, 0.0), 4.0 * synthetic::across()};
  synthetic::Scene left_{7};
  synthetic::Scene right_{11};
  bool with_info_ = true;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<delivery_bot_side_vision::SideVisionNode> node_;
  std::shared_ptr<rclcpp::Node> feeder_;
  std::vector<rclcpp::Publisher<Image>::SharedPtr> image_pubs_;
  std::vector<rclcpp::Publisher<CameraInfo>::SharedPtr> info_pubs_;
  rclcpp::Publisher<TFMessage>::SharedPtr tf_pub_;
  rclcpp::Publisher<GridStepState>::SharedPtr state_pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
  std::vector<PointCloud2> clouds_;
};

std::vector<Eigen::Vector3d> points(const PointCloud2 & cloud)
{
  std::vector<Eigen::Vector3d> out;
  for (std::uint32_t i = 0; i < cloud.width; ++i) {
    std::array<float, 3> xyz{};
    std::memcpy(xyz.data(), &cloud.data[static_cast<std::size_t>(i) * cloud.point_step], sizeof(xyz));
    out.emplace_back(xyz[0], xyz[1], xyz[2]);
  }
  return out;
}

TEST_F(SideVisionNodeTest, NothingWhileMovingThenOneCloudPerStampAfterTheHalt)
{
  start(true);
  publish_state(GridStepState::MOVE_ONE_STEP, kStart);
  for (int i = 0; i < 5; ++i) {
    publish_frames(i, kStart + (i * kDt));
  }
  EXPECT_TRUE(clouds_.empty());

  const std::int64_t halt = kStart + (5 * kDt);
  publish_state(GridStepState::HALT, halt);
  for (int i = 5; i < 9; ++i) {
    publish_frames(i, kStart + (i * kDt));
  }
  spin_until([this] { return clouds_.size() >= 2; });
  ASSERT_EQ(clouds_.size(), 2U);  // middle frames 6 and 7
  EXPECT_EQ(rclcpp::Time(clouds_[0].header.stamp).nanoseconds(), kStart + (6 * kDt));
  EXPECT_EQ(rclcpp::Time(clouds_[1].header.stamp).nanoseconds(), kStart + (7 * kDt));
  EXPECT_EQ(clouds_[0].header.frame_id, "base_link");
}

TEST_F(SideVisionNodeTest, PointIsTheGroundContactInBaseLink)
{
  start(true);
  publish_state(GridStepState::HALT, kStart);
  for (int i = 0; i < 3; ++i) {
    publish_frames(i, kStart + (i * kDt));
  }
  spin_until([this] { return !clouds_.empty(); });
  ASSERT_EQ(clouds_.size(), 1U);
  const auto found = points(clouds_[0]);
  ASSERT_EQ(found.size(), 1U);                                           // the right camera sees nothing
  const Eigen::Vector3d truth = mover_.start + (0.1 * mover_.velocity);  // middle frame
  EXPECT_LT((found[0].head<2>() - truth.head<2>()).norm(), 0.2);
}

TEST_F(SideVisionNodeTest, MovingAgainDropsTheHistory)
{
  start(true);
  publish_state(GridStepState::HALT, kStart);
  for (int i = 0; i < 3; ++i) {
    publish_frames(i, kStart + (i * kDt));
  }
  spin_until([this] { return !clouds_.empty(); });
  ASSERT_EQ(clouds_.size(), 1U);
  publish_state(GridStepState::MOVE_ONE_STEP, kStart + (3 * kDt));
  for (int i = 3; i < 6; ++i) {
    publish_frames(i, kStart + (i * kDt));
  }
  spin_for(std::chrono::milliseconds(300));
  EXPECT_EQ(clouds_.size(), 1U);
  // Halted again: three new frames are needed before the next cloud.
  publish_state(GridStepState::HALT, kStart + (6 * kDt));
  publish_frames(6, kStart + (6 * kDt));
  publish_frames(7, kStart + (7 * kDt));
  spin_for(std::chrono::milliseconds(200));
  EXPECT_EQ(clouds_.size(), 1U);
  publish_frames(8, kStart + (8 * kDt));
  spin_until([this] { return clouds_.size() >= 2; });
  ASSERT_EQ(clouds_.size(), 2U);
  EXPECT_EQ(rclcpp::Time(clouds_[1].header.stamp).nanoseconds(), kStart + (7 * kDt));
}

TEST_F(SideVisionNodeTest, FramesFromBeforeTheHaltDontCount)
{
  start(true);
  publish_state(GridStepState::HALT, kStart + (2 * kDt));
  for (int i = 0; i < 4; ++i) {  // frames 0 and 1 are older than the halt
    publish_frames(i, kStart + (i * kDt));
  }
  spin_until([this] { return !clouds_.empty(); }, std::chrono::milliseconds(500));
  EXPECT_TRUE(clouds_.empty());  // only frames 2 and 3 count: not three yet
  publish_frames(4, kStart + (4 * kDt));
  spin_until([this] { return !clouds_.empty(); });
  ASSERT_EQ(clouds_.size(), 1U);
  EXPECT_EQ(rclcpp::Time(clouds_[0].header.stamp).nanoseconds(), kStart + (3 * kDt));
}

TEST_F(SideVisionNodeTest, EmptyCloudsWhenNothingMoves)
{
  start(false);
  mover_.velocity = Eigen::Vector3d::Zero();
  for (int i = 0; i < 4; ++i) {
    publish_frames(i, kStart + (i * kDt));
  }
  spin_until([this] { return clouds_.size() >= 2; });
  ASSERT_EQ(clouds_.size(), 2U);
  EXPECT_EQ(clouds_[0].width, 0U);
  EXPECT_EQ(clouds_[1].width, 0U);
}

TEST_F(SideVisionNodeTest, MissingCameraIsWaitedForAtMostPairTimeout)
{
  start(false);
  for (int i = 0; i < 6; ++i) {
    publish_frames(i, kStart + (i * kDt), /*right=*/false);
  }
  // Detections for middle frames 1..4; frame k is published once frame k + 2 (> 0.15 s newer) is detected.
  spin_until([this] { return clouds_.size() >= 2; });
  ASSERT_EQ(clouds_.size(), 2U);
  EXPECT_EQ(rclcpp::Time(clouds_[0].header.stamp).nanoseconds(), kStart + (1 * kDt));
  EXPECT_EQ(points(clouds_[0]).size(), 1U);
}

TEST_F(SideVisionNodeTest, ClockResetRestartsTheHistory)
{
  start(false, true, {"left"});
  publish_frames(0, kStart, /*right=*/false);
  publish_frames(1, kStart + kDt, /*right=*/false);
  // The clock jumps back: these two frames must not be differenced against the old ones.
  publish_frames(2, kDt, /*right=*/false);
  publish_frames(3, 2 * kDt, /*right=*/false);
  spin_for(std::chrono::milliseconds(200));
  EXPECT_TRUE(clouds_.empty());
  publish_frames(4, 3 * kDt, /*right=*/false);
  spin_until([this] { return !clouds_.empty(); });
  ASSERT_EQ(clouds_.size(), 1U);
  EXPECT_EQ(rclcpp::Time(clouds_[0].header.stamp).nanoseconds(), 2 * kDt);
}

TEST_F(SideVisionNodeTest, NoCameraInfoNoCloud)
{
  start(false, /*with_info=*/false);
  for (int i = 0; i < 5; ++i) {
    publish_frames(i, kStart + (i * kDt));
  }
  spin_for(std::chrono::milliseconds(300));
  EXPECT_TRUE(clouds_.empty());
}

TEST_F(SideVisionNodeTest, SingleCamera)
{
  start(false, true, {"left"});
  for (int i = 0; i < 4; ++i) {
    publish_frames(i, kStart + (i * kDt), /*right=*/false);
  }
  spin_until([this] { return clouds_.size() >= 2; });
  ASSERT_EQ(clouds_.size(), 2U);
  EXPECT_EQ(points(clouds_[1]).size(), 1U);
}

}  // namespace
