#include "delivery_bot_side_vision/motion_detector.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace delivery_bot_side_vision
{

namespace
{

void require_odd(int value, const char * name)
{
  if (value < 1 || value % 2 == 0) {
    throw std::invalid_argument(std::string(name) + " must be odd and >= 1");
  }
}

cv::Mat element(int shape, int size)
{
  return size > 1 ? cv::getStructuringElement(shape, cv::Size(size, size)) : cv::Mat();
}

}  // namespace

void DetectorParams::validate() const
{
  require_odd(blur_kernel, "blur_kernel");
  require_odd(open_kernel, "open_kernel");
  require_odd(close_kernel, "close_kernel");
  if (diff_threshold < 1 || diff_threshold > 254) {
    throw std::invalid_argument("diff_threshold must be in [1, 254]");
  }
  if (min_area < 1 || max_area < min_area || min_height < 1 || max_aspect < 1.0) {
    throw std::invalid_argument("need 1 <= min_area <= max_area, min_height >= 1 and max_aspect >= 1");
  }
}

MotionDetector::MotionDetector(const DetectorParams & params)
: params_(params)
{
  params_.validate();
  open_element_ = element(cv::MORPH_ELLIPSE, params_.open_kernel);
  // A rectangle: OpenCV filters it separably, which matters at this size (~3x faster than an ellipse).
  close_element_ = element(cv::MORPH_RECT, params_.close_kernel);
}

void MotionDetector::reset() { frames_.clear(); }

cv::Mat MotionDetector::changed(const cv::Mat & a, const cv::Mat & b) const
{
  cv::Mat difference;
  cv::absdiff(a, b, difference);
  if (difference.channels() == 3) {
    std::vector<cv::Mat> channels;
    cv::split(difference, channels);
    cv::max(channels[0], channels[1], difference);
    cv::max(difference, channels[2], difference);
  }
  cv::threshold(difference, difference, params_.diff_threshold, 255, cv::THRESH_BINARY);
  return difference;
}

std::optional<Detection> MotionDetector::add(const cv::Mat & frame, std::int64_t stamp)
{
  if (frame.empty() || frame.depth() != CV_8U || (frame.channels() != 3 && frame.channels() != 1)) {
    throw std::invalid_argument("frames must be 8-bit RGB or grey");
  }
  cv::Mat image;
  if (frame.channels() == 3 && !params_.use_color) {
    cv::cvtColor(frame, image, cv::COLOR_RGB2GRAY);
  } else {
    image = frame.clone();
  }
  if (params_.blur_kernel > 1) {
    cv::GaussianBlur(image, image, cv::Size(params_.blur_kernel, params_.blur_kernel), 0.0);
  }
  if (
    !frames_.empty() && (frames_.back().image.size() != image.size() || frames_.back().image.type() != image.type())) {
    frames_.clear();
  }
  frames_.push_back({std::move(image), stamp});
  while (frames_.size() > 3) {
    frames_.pop_front();
  }
  if (frames_.size() < 3) {
    return std::nullopt;
  }

  const cv::Mat first = changed(frames_[0].image, frames_[1].image);
  const cv::Mat second = changed(frames_[1].image, frames_[2].image);
  cv::Mat mask;
  if (params_.combine_or) {
    cv::bitwise_or(first, second, mask);
  } else {
    cv::bitwise_and(first, second, mask);
  }
  if (!open_element_.empty()) {
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, open_element_);
  }
  if (!close_element_.empty()) {
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, close_element_);
  }

  cv::Mat labels;
  cv::Mat stats;
  cv::Mat centroids;
  const int count = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);
  Detection detection;
  detection.stamp = frames_[1].stamp;
  for (int label = 1; label < count; ++label) {  // 0 is the background
    const int area = stats.at<int>(label, cv::CC_STAT_AREA);
    const cv::Rect box(
      stats.at<int>(label, cv::CC_STAT_LEFT), stats.at<int>(label, cv::CC_STAT_TOP),
      stats.at<int>(label, cv::CC_STAT_WIDTH), stats.at<int>(label, cv::CC_STAT_HEIGHT));
    const double aspect =
      std::max(static_cast<double>(box.width) / box.height, static_cast<double>(box.height) / box.width);
    if (
      area < params_.min_area || area > params_.max_area || box.height < params_.min_height ||
      aspect > params_.max_aspect) {
      continue;
    }
    detection.blobs.push_back({box, area, cv::Point2d(box.x + (0.5 * box.width), box.y + box.height - 0.5)});
  }
  std::sort(detection.blobs.begin(), detection.blobs.end(), [](const Blob & a, const Blob & b) {
    const int a_bottom = a.box.y + a.box.height;
    const int b_bottom = b.box.y + b.box.height;
    return a_bottom != b_bottom ? a_bottom < b_bottom : a.box.x < b.box.x;
  });
  return detection;
}

}  // namespace delivery_bot_side_vision
