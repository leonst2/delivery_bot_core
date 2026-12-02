// Moving-object detection in one side camera while the robot stands still (delivery_bot_core#33).
//
// Three-frame differencing, all in OpenCV: |f0 - f1| and |f1 - f2| (largest RGB channel difference per pixel, or grey
// levels), thresholded and combined (OR by default, see DetectorParams::combine_or). Morphological open/close cleans
// the mask, connected components become blobs, gated by size and shape.
#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace delivery_bot_side_vision
{

struct DetectorParams
{
  int diff_threshold = 25;  // grey levels a pixel must change in both intervals
  int blur_kernel = 1;      // Gaussian blur before differencing (odd, 1 = off); it lowers the mask's bottom edge
  int open_kernel = 3;      // removes speckle (odd, 1 = off)
  int close_kernel = 25;    // joins the parts of one object (odd, 1 = off): uniform patches leave gaps in the mask
  int min_area = 150;       // px, of the mask component
  int max_area = 150000;    // px; a cyclist 2.5 m away covers ~90000 px of 640 x 360
  int min_height = 20;      // px, of the bounding box
  double max_aspect = 4.0;  // max(width / height, height / width) of the bounding box
  // How the two differences are combined. AND keeps only the object at its middle-frame position, but a uniformly
  // coloured object leaves only its moving edges (the bottom of a wheel never changes). OR keeps the object at all
  // three positions, which at constant speed are symmetric around the middle one.
  bool combine_or = true;
  // Difference the RGB channels (the largest per pixel) instead of grey levels: a yellow object on blue-grey
  // shadowed ground can have the same grey level.
  bool use_color = true;

  // Throws std::invalid_argument if a value is out of range.
  void validate() const;
};

struct Blob
{
  cv::Rect box;         // bounding box in the middle frame
  int area = 0;         // px of the component
  cv::Point2d contact;  // ground contact: centre of the box's lowest pixel row (pixel-edge coordinates)
};

struct Detection
{
  std::int64_t stamp = 0;   // of the middle frame, which the blobs belong to
  std::vector<Blob> blobs;  // sorted by (bottom edge, left edge), so equal input gives equal order
};

class MotionDetector
{
public:
  explicit MotionDetector(const DetectorParams & params);

  // Adds an 8-bit RGB (CV_8UC3) or grey (CV_8UC1) frame. From the third frame on, returns the detection for the
  // middle one of the last three; before that nullopt. Frames must all have the same size, else the history
  // restarts with this frame.
  std::optional<Detection> add(const cv::Mat & frame, std::int64_t stamp);

  // Forgets the frame history (the robot started moving).
  void reset();

  [[nodiscard]] std::size_t frames() const { return frames_.size(); }

private:
  struct Frame
  {
    cv::Mat image;  // blurred RGB (use_color) or grey
    std::int64_t stamp;
  };

  // Per-pixel difference of two frames, thresholded to 0/255.
  [[nodiscard]] cv::Mat changed(const cv::Mat & a, const cv::Mat & b) const;

  DetectorParams params_;
  cv::Mat open_element_;
  cv::Mat close_element_;
  std::deque<Frame> frames_;
};

}  // namespace delivery_bot_side_vision
