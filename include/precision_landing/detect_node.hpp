#ifndef PRECISION_LANDING__DETECT_NODE_HPP_
#define PRECISION_LANDING__DETECT_NODE_HPP_

#include <aruco/fractaldetector.h>
#include <dib_msgs/msg/landing_target6_d.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/transform_broadcaster.h>

#include <memory>
#include <string>

namespace precision_landing
{

class DetectNode : public rclcpp::Node
{
public:
  explicit DetectNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  template<typename T>
  T declare_and_get(const std::string & name, const T & default_val)
  {
    return this->has_parameter(name)
      ? this->get_parameter(name).get_value<T>()
      : this->declare_parameter<T>(name, default_val);
  }

  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
  bool acceptPose(const tf2::Vector3 & tvec, std::string & reject_reason);
  void publishTarget(
    const std_msgs::msg::Header & header,
    const tf2::Vector3 & tvec,
    const tf2::Matrix3x3 & rotation,
    int32_t tag_id);
  void publishTrackerStateOnly(const std_msgs::msg::Header & header);
  void drawLatencyOverlay(cv::Mat & image, bool dist_valid, double dist_m, const std::string & ids);

  aruco::FractalDetector detector_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr marker_pose_pub_;
  rclcpp::Publisher<dib_msgs::msg::LandingTarget6D>::SharedPtr target_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  sensor_msgs::msg::CameraInfo last_camera_info_;
  bool camera_info_initialized_{false};

  double marker_size_{0.5};
  double min_tracking_z_{0.15};
  double max_tracking_z_{20.0};
  double max_pose_jump_m_{2.0};
  int acquire_good_frames_{8};
  int lost_bad_frames_{10};
  bool publish_annotated_image_{true};
  bool show_latency_overlay_{true};
  double latency_warn_ms_{100.0};

  int good_frame_count_{0};
  int bad_frame_count_{0};
  uint8_t tracking_state_{dib_msgs::msg::LandingTarget6D::LOST};
  bool have_last_tvec_{false};
  tf2::Vector3 last_tvec_{0.0, 0.0, 0.0};

  size_t frame_count_{0};
  size_t detection_count_{0};
  size_t fps_frame_count_{0};
  double current_fps_{0.0};
  double last_processing_latency_ms_{0.0};
  double last_source_latency_ms_{0.0};
  bool source_latency_valid_{false};

  rclcpp::Time last_fps_time_;
  rclcpp::Time last_no_detection_log_;
  rclcpp::Time last_pose_log_;
  rclcpp::Time last_pose_failed_log_;
  rclcpp::Time last_latency_log_;
};

}  // namespace precision_landing

#endif  // PRECISION_LANDING__DETECT_NODE_HPP_
