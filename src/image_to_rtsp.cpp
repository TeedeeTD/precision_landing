#include "precision_landing/image_to_rtsp.hpp"
#include "precision_landing/cv_bridge_helper.hpp"

namespace precision_landing
{

ImageToRtsp::ImageToRtsp(const rclcpp::NodeOptions & options)
: Node("image_to_rtsp", options)
{
  image_topic_ = this->declare_parameter<std::string>("image_topic", "/siyi/fractal_debug");
  rtsp_url_ = this->declare_parameter<std::string>("rtsp_url", "rtmp://127.0.0.1:1935/siyi_aruco");
  fps_ = this->declare_parameter<double>("fps", 25.0);

  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    image_topic_, 10, std::bind(&ImageToRtsp::image_callback, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "ImageToRtsp started: sub=%s push=%s fps=%.1f",
    image_topic_.c_str(), rtsp_url_.c_str(), fps_);
}

ImageToRtsp::~ImageToRtsp()
{
  if (writer_.isOpened()) {
    writer_.release();
    RCLCPP_INFO(this->get_logger(), "VideoWriter released");
  }
}

void ImageToRtsp::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  try {
    cv::Mat frame = imageMsgToMat(msg);
    if (frame.empty()) {
      return;
    }

    cv::Mat bgr_frame;
    if (frame.channels() == 1) {
      cv::cvtColor(frame, bgr_frame, cv::COLOR_GRAY2BGR);
    } else {
      bgr_frame = frame;
    }

    if (!writer_.isOpened()) {
      RCLCPP_INFO(this->get_logger(), "Initializing VideoWriter %dx%d @ %.1f FPS",
        bgr_frame.cols, bgr_frame.rows, fps_);
      const std::string pipeline =
        "appsrc ! videoconvert ! "
        "x264enc tune=zerolatency bitrate=2000 speed-preset=ultrafast ! "
        "flvmux streamable=true ! "
        "rtmpsink location=\"" + rtsp_url_ + "\"";
      writer_.open(pipeline, cv::CAP_GSTREAMER, 0, fps_, bgr_frame.size(), true);
      if (!writer_.isOpened()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open RTMP writer pipeline: %s", pipeline.c_str());
        return;
      }
      RCLCPP_INFO(this->get_logger(), "GStreamer RTMP writer opened successfully");
    }

    writer_.write(bgr_frame);
    if (++frame_count_ % 100 == 0) {
      RCLCPP_INFO(this->get_logger(), "Pushed %d frames to %s", frame_count_, rtsp_url_.c_str());
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Exception in image callback: %s", e.what());
  }
}

}  // namespace precision_landing

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(precision_landing::ImageToRtsp)
