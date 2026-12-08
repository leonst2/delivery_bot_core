#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "delivery_bot_stereo/stereo_node.hpp"

namespace
{

using delivery_bot_interfaces::msg::Heartbeat;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;
using tf2_msgs::msg::TFMessage;

class StereoNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    setenv("ROS_DOMAIN_ID", "134", 1);
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node_ = std::make_shared<delivery_bot_stereo::StereoNode>();
    feeder_ = std::make_shared<rclcpp::Node>("stereo_test_feeder");
    for (int i = 0; i < 2; ++i) {
      const std::string side = i == 0 ? "left" : "right";
      image_[i] = feeder_->create_publisher<Image>("/stereo/" + side + "/image_raw", rclcpp::SensorDataQoS());
      info_[i] = feeder_->create_publisher<CameraInfo>("/stereo/" + side + "/camera_info", rclcpp::SensorDataQoS());
    }
    tf_ = feeder_->create_publisher<TFMessage>("/tf_static", rclcpp::QoS(1).reliable().transient_local());
    disparity_ = feeder_->create_subscription<Image>(
      "/stereo/disparity", rclcpp::SensorDataQoS(), [this](const Image & msg) { disparities_.push_back(msg); });
    points_ = feeder_->create_subscription<PointCloud2>(
      "/stereo/points", rclcpp::SensorDataQoS(), [this](const PointCloud2 & msg) { clouds_.push_back(msg); });
    heartbeat_ = feeder_->create_subscription<Heartbeat>(
      "/heartbeat", 10, [this](const Heartbeat & msg) { heartbeats_.push_back(msg); });
    executor_.add_node(node_);
    executor_.add_node(feeder_);
    spin(std::chrono::milliseconds(400));
  }

  void TearDown() override
  {
    executor_.remove_node(node_);
    executor_.remove_node(feeder_);
  }

  void spin(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  void calibration(bool publish_tf = true)
  {
    TFMessage tf;
    for (int side = 0; side < 2; ++side) {
      CameraInfo c;
      c.header.frame_id = side == 0 ? "left_optical" : "right_optical";
      c.width = 160;
      c.height = 120;
      c.distortion_model = "plumb_bob";
      c.k = {515, 0, 79.5, 0, 515, 59.5, 0, 0, 1};
      c.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
      c.p = {515, 0, 79.5, side == 0 ? 0.0 : -515.0 * 0.062, 0, 515, 59.5, 0, 0, 0, 1, 0};
      c.d = {0, 0, 0, 0, 0};
      info_[side]->publish(c);
      geometry_msgs::msg::TransformStamped t;
      t.header.frame_id = "base_link";
      t.child_frame_id = c.header.frame_id;
      t.transform.translation.x = side == 0 ? 0.0 : 0.062;
      t.transform.rotation.w = 1;
      tf.transforms.push_back(t);
    }
    if (publish_tf) {
      tf_->publish(tf);
    }
    spin(std::chrono::milliseconds(300));
  }

  static std::array<Image, 2> images(int left_stamp, int right_stamp)
  {
    std::array<Image, 2> pair;
    std::mt19937 rng(42);
    for (int i = 0; i < 2; ++i) {
      pair[i].header.frame_id = i == 0 ? "left_optical" : "right_optical";
      pair[i].header.stamp.sec = i == 0 ? left_stamp : right_stamp;
      pair[i].width = 160;
      pair[i].height = 120;
      pair[i].encoding = "rgb8";
      pair[i].step = 480;
      pair[i].data.resize(std::size_t{160} * 120 * 3);
    }
    for (std::size_t i = 0; i < pair[0].data.size(); i += 3) {
      const auto value = static_cast<std::uint8_t>(rng() & 255U);
      pair[0].data[i] = pair[0].data[i + 1] = pair[0].data[i + 2] = value;
    }
    for (int y = 0; y < 120; ++y) {
      for (int x = 0; x < 152; ++x) {
        for (int channel = 0; channel < 3; ++channel) {
          pair[1].data[3 * (static_cast<std::size_t>(y) * 160 + x) + channel] =
            pair[0].data[3 * (static_cast<std::size_t>(y) * 160 + x + 8) + channel];
        }
      }
    }
    return pair;
  }

  std::shared_ptr<delivery_bot_stereo::StereoNode> node_;
  rclcpp::Node::SharedPtr feeder_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::array<rclcpp::Publisher<Image>::SharedPtr, 2> image_;
  std::array<rclcpp::Publisher<CameraInfo>::SharedPtr, 2> info_;
  rclcpp::Publisher<TFMessage>::SharedPtr tf_;
  rclcpp::Subscription<Image>::SharedPtr disparity_;
  rclcpp::Subscription<PointCloud2>::SharedPtr points_;
  rclcpp::Subscription<Heartbeat>::SharedPtr heartbeat_;
  std::vector<Image> disparities_;
  std::vector<PointCloud2> clouds_;
  std::vector<Heartbeat> heartbeats_;
};

TEST_F(StereoNodeTest, RequiresEnoughDisparitiesForUniqueness)  // NOLINT(readability-function-cognitive-complexity)
{
  for (const int maximum : {1, 2, 3}) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("max_disparity", maximum)});
    EXPECT_THROW(const delivery_bot_stereo::StereoNode node(options), std::invalid_argument);
  }
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("max_disparity", 4)});
  EXPECT_NO_THROW(const delivery_bot_stereo::StereoNode node(options));
}

TEST_F(StereoNodeTest, WaitingForInputsIsHealthy)
{
  spin(std::chrono::milliseconds(2300));
  ASSERT_FALSE(heartbeats_.empty());
  EXPECT_EQ(heartbeats_.back().status, Heartbeat::OK);
  EXPECT_EQ(heartbeats_.back().detail, "waiting for stereo images and calibration");
  EXPECT_TRUE(disparities_.empty());
  EXPECT_TRUE(clouds_.empty());
}

TEST_F(StereoNodeTest, ImagesWithoutCalibrationWarn)
{
  auto pair = images(1, 1);
  image_[0]->publish(pair[0]);
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(300));
  ASSERT_FALSE(heartbeats_.empty());
  EXPECT_EQ(heartbeats_.back().status, Heartbeat::WARN);
  EXPECT_EQ(heartbeats_.back().detail, "waiting for camera_info");
  EXPECT_TRUE(clouds_.empty());
}

TEST_F(StereoNodeTest, PairsSameStampsAndPublishesOpticalDisparityAndBaseCloud)
{
  calibration();
  auto pair = images(1, 2);
  image_[0]->publish(pair[0]);
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(300));
  EXPECT_TRUE(disparities_.empty());
  pair[1].header.stamp.sec = 1;
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(500));
  ASSERT_EQ(disparities_.size(), 1U);
  ASSERT_EQ(clouds_.size(), 1U);
  EXPECT_EQ(disparities_[0].header.frame_id, "left_optical");
  EXPECT_EQ(disparities_[0].header.stamp.sec, 1);
  EXPECT_EQ(disparities_[0].encoding, "32FC1");
  EXPECT_EQ(disparities_[0].data.size(), std::size_t{160} * 120 * sizeof(float));
  EXPECT_EQ(clouds_[0].header.frame_id, "base_link");
  EXPECT_EQ(clouds_[0].header.stamp.sec, 1);
  EXPECT_GT(clouds_[0].width, 0U);
  ASSERT_FALSE(heartbeats_.empty());
  EXPECT_EQ(heartbeats_.back().node, "stereo");
  EXPECT_EQ(heartbeats_.back().status, Heartbeat::OK);
}

TEST_F(StereoNodeTest, StaleImagesWarnAndSuccessfulPairRecovers)
{
  calibration();
  auto pair = images(1, 1);
  image_[0]->publish(pair[0]);
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(300));
  ASSERT_EQ(clouds_.size(), 1U);
  spin(std::chrono::milliseconds(2300));
  ASSERT_FALSE(heartbeats_.empty());
  EXPECT_EQ(heartbeats_.back().status, Heartbeat::WARN);
  EXPECT_EQ(heartbeats_.back().detail, "stereo images are stale");

  pair = images(2, 2);
  image_[0]->publish(pair[0]);
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(300));
  ASSERT_EQ(clouds_.size(), 2U);
  EXPECT_EQ(heartbeats_.back().status, Heartbeat::OK);
}

TEST_F(StereoNodeTest, MissingTransformDoesNotPublishMisframedCloud)
{
  calibration(false);
  auto pair = images(1, 1);
  image_[0]->publish(pair[0]);
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(300));
  EXPECT_TRUE(clouds_.empty());
  ASSERT_FALSE(heartbeats_.empty());
  EXPECT_EQ(heartbeats_.back().status, Heartbeat::WARN);
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST_F(StereoNodeTest, PairsAfterTimestampRewindWithFullPendingQueue)
{
  calibration();
  auto pair = images(100, 100);
  for (int stamp = 100; stamp < 108; ++stamp) {
    pair[0].header.stamp.sec = stamp;
    image_[0]->publish(pair[0]);
    spin(std::chrono::milliseconds(30));
  }

  pair[0].header.stamp.sec = 0;
  pair[1].header.stamp.sec = 0;
  image_[0]->publish(pair[0]);
  spin(std::chrono::milliseconds(100));
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(500));
  ASSERT_EQ(disparities_.size(), 1U);
  ASSERT_EQ(clouds_.size(), 1U);
  EXPECT_EQ(disparities_[0].header.stamp.sec, 0);
  EXPECT_EQ(clouds_[0].header.stamp.sec, 0);

  pair[1].header.stamp.sec = 100;
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(100));
  EXPECT_EQ(disparities_.size(), 1U);

  pair[1].header.stamp.sec = 101;
  image_[1]->publish(pair[1]);
  spin(std::chrono::milliseconds(500));
  ASSERT_EQ(disparities_.size(), 2U);
  ASSERT_EQ(clouds_.size(), 2U);
  EXPECT_EQ(disparities_[1].header.stamp.sec, 101);
  EXPECT_EQ(clouds_[1].header.stamp.sec, 101);
}

}  // namespace
