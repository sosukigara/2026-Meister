// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_IMAGE_UTIL_HPP_
#define MEISTER_VISION_IMAGE_UTIL_HPP_

#include <stdexcept>
#include <string>

#include <opencv2/core/mat.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace umeonigiri_vision {

class ImageConversionError : public std::runtime_error {
 public:
  explicit ImageConversionError(const std::string& what)
      : std::runtime_error(what) {}
};

cv::Mat BgrFromImageMsg(const sensor_msgs::msg::Image& msg);

// Returns a zero-copy read-only view for bgr8 (must not outlive msg), or converts other encodings.
cv::Mat BgrViewOrConvertFromImageMsg(const sensor_msgs::msg::Image& msg);

sensor_msgs::msg::Image ImageMsgFromBgr(const cv::Mat& bgr);

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_IMAGE_UTIL_HPP_
