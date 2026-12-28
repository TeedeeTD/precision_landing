#ifndef PRECISION_LANDING__CV_BRIDGE_HELPER_HPP_
#define PRECISION_LANDING__CV_BRIDGE_HELPER_HPP_

#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include <opencv2/opencv.hpp>
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"

namespace precision_landing
{

inline cv::Mat imageMsgToMat(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  const int type = (msg->encoding == "mono8")
    ? CV_8UC1
    : ((msg->encoding == "bgr8" || msg->encoding == "rgb8") ? CV_8UC3 : -1);
  if (type < 0) {
    throw std::runtime_error("Unsupported image encoding in cv_bridge_helper: " + msg->encoding);
  }
  // Zero-copy Mat view over the ROS message buffer.
  return cv::Mat(msg->height, msg->width, type, const_cast<uint8_t *>(msg->data.data()), msg->step);
}

inline sensor_msgs::msg::Image::UniquePtr matToImageMsg(
  const cv::Mat & mat, const std_msgs::msg::Header & header, const std::string & encoding)
{
  auto msg = std::make_unique<sensor_msgs::msg::Image>();
  msg->header = header;
  msg->height = mat.rows;
  msg->width = mat.cols;
  msg->encoding = encoding;
  msg->is_bigendian = false;
  msg->step = mat.step;
  const size_t size = mat.step * mat.rows;
  msg->data.resize(size);
  std::memcpy(msg->data.data(), mat.data, size);
  return msg;
}

}  // namespace precision_landing

#endif  // PRECISION_LANDING__CV_BRIDGE_HELPER_HPP_
