#ifndef PRECISION_LANDING__DETECT_NODE_HPP_
#define PRECISION_LANDING__DETECT_NODE_HPP_

#include "precision_landing/dib_detector.hpp"
#include <dib_msgs/msg/landing_target6_d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2/LinearMath/Vector3.h>
#include <memory>
#include <opencv2/core.hpp>
#include <string>

namespace precision_landing
{

class DetectNode : public rclcpp::Node
{
public:
  explicit DetectNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void onImage(const sensor_msgs::msg::Image::SharedPtr msg);
  bool acceptPose(const tf2::Vector3 & t, std::string & reason);
  void publishEmpty(const std_msgs::msg::Header & header);
  void publishMiss(const std_msgs::msg::Header & header);

  std::unique_ptr<dib::Detector> detector_;
  cv::Matx33d K_{749.338, 0.0, 640.0, 0.0, 749.338, 360.0, 0.0, 0.0, 1.0};
  bool has_distortion_{false};
  cv::Mat map1_, map2_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<dib_msgs::msg::LandingTarget6D>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr proc_time_pub_;

  sensor_msgs::msg::CameraInfo last_info_;
  bool info_ready_{false};

  double marker_size_{0.5}, min_z_{0.15}, max_z_{20.0}, max_jump_{2.0};
  bool publish_annotated_{true};

  int good_cnt_{0}, bad_cnt_{0};
  uint8_t state_{dib_msgs::msg::LandingTarget6D::LOST};
  bool have_last_{false};
  tf2::Vector3 last_t_{0.0, 0.0, 0.0};
  bool has_roi_{false};
  cv::Rect last_bbox_;
  int last_tag_id_{-1};
  int small_id_frames_{0};
  rclcpp::Time last_log_;
};

}  // namespace precision_landing

#endif  // PRECISION_LANDING__DETECT_NODE_HPP_
