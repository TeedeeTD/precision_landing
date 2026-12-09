/*
 * This file is part of the aruco_fractal_tracker distribution (https://github.com/dimianx/aruco_fractal_tracker).
 * Copyright (c) 2024-2025 Dmitry Anikin <dmitry.anikin@proton.me>.
 * Modified for Jetson Orin Nano Zero-Copy NVDEC (SIYI A8 RTSP) + NVIDIA VPI GPU Preprocessing.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef PRECISION_LANDING__ARUCO_FRACTAL_TRACKER_NODE_HPP_
#define PRECISION_LANDING__ARUCO_FRACTAL_TRACKER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <dib_msgs/msg/landing_target6_d.hpp>
#include <dib_msgs/msg/box_telemetry.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/transform_broadcaster.h>

#include <aruco/fractaldetector.h>
#include <opencv2/opencv.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#ifdef HAVE_JETSON_NVMM_VPI
#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <nvbufsurface.h>
#include <vpi/Image.h>
#include <vpi/Status.h>
#include <vpi/Stream.h>
#include <vpi/OpenCVInterop.hpp>
#include <vpi/algo/ConvertImageFormat.h>
#include <vpi/algo/MorphologicalFilter.h>
#endif

namespace fractal_tracker
{
class ArucoFractalTracker : public rclcpp::Node
{
public:
  explicit ArucoFractalTracker(const rclcpp::NodeOptions& options);
  ~ArucoFractalTracker() override;

private:
  aruco::FractalDetector detector_;
  mutable std::mutex state_mutex_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr uav_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr lander_state_sub_;
  rclcpp::Subscription<dib_msgs::msg::BoxTelemetry>::SharedPtr box_telemetry_sub_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr preprocessed_image_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr marker_pose_pub_;
  rclcpp::Publisher<dib_msgs::msg::LandingTarget6D>::SharedPtr target_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  geometry_msgs::msg::PoseStamped::SharedPtr last_uav_pose_;

  sensor_msgs::msg::CameraInfo last_camera_info_;
  bool camera_info_initialized_{false};

  double marker_size_{0.5};
  double min_tracking_z_{0.15};
  double max_tracking_z_{12.0};
  double max_pose_jump_m_{2.0};
  double camera_x_to_east_sign_{-1.0};
  double camera_y_to_north_sign_{1.0};
  double camera_offset_x_{0.1517};
  double camera_offset_y_{0.0};
  int acquire_good_frames_{5};
  int lost_bad_frames_{3};
  int good_frame_count_{0};
  int bad_frame_count_{0};
  uint8_t tracking_state_{dib_msgs::msg::LandingTarget6D::LOST};
  bool have_last_tvec_{false};
  tf2::Vector3 last_tvec_{0.0, 0.0, 0.0};
  bool show_latency_overlay_{true};
  double latency_warn_ms_{100.0};
  bool enable_morphology_{true};
  int morphology_kernel_size_{5};
  cv::Mat cpu_morph_kernel_;

  // Direct SIYI A8 RTSP Hardware Decode (NVDEC -> NVMM -> VPI CUDA -> Unified Memory cv::Mat)
  bool use_siyi_rtsp_nvmm_{false};
  std::string siyi_rtsp_url_{"rtsp://192.168.144.25:8554/main.264"};
  std::string siyi_rtsp_codec_{"h264"};
  std::string siyi_rtsp_protocol_{"udp"};
  int siyi_rtsp_latency_ms_{15};
  std::string siyi_frame_id_{"siyi_a8_optical_frame"};
  double siyi_stamp_offset_ms_{0.0};

  std::atomic<bool> rtsp_running_{false};
  std::thread rtsp_thread_;

#ifdef HAVE_JETSON_NVMM_VPI
  VPIStream vpi_stream_{nullptr};
  VPIImage vpi_gray_{nullptr};
  VPIImage vpi_morph_tmp_{nullptr};
  VPIImage vpi_morph_out_{nullptr};
  int vpi_alloc_w_{0};
  int vpi_alloc_h_{0};
  int vpi_ksize_{5};
  std::vector<int8_t> vpi_morph_kernel_;
  std::unordered_map<int, VPIImage> nvmm_vpi_cache_;

  bool ensureVpiBuffers(int width, int height);
  void destroyVpiResources();
  void rtspNvmmCaptureLoop();
  std::string buildSiyiGstreamerPipeline() const;
#endif

  size_t frame_count_{0};
  size_t detection_count_{0};
  double last_processing_latency_ms_{0.0};
  double last_source_latency_ms_{0.0};
  bool source_latency_valid_{false};
  rclcpp::Time last_no_detection_log_;
  rclcpp::Time last_pose_log_;
  rclcpp::Time last_pose_failed_log_;
  rclcpp::Time last_latency_log_;
  std::string last_detected_ids_str_{"None"};
  std::string last_lander_state_{"UNKNOWN"};
  double last_box_yaw_{0.0};
  bool last_box_yaw_valid_{false};
  double current_fps_{0.0};
  rclcpp::Time last_fps_time_;
  size_t fps_frame_count_{0};

  long last_sys_total_{0};
  long last_sys_idle_{0};
  long last_proc_ticks_{0};
  double system_cpu_usage_{0.0};
  double process_cpu_usage_{0.0};
  double last_marker_distance_{0.0};
  bool last_marker_distance_valid_{false};

  bool getSystemCPUStats(long& idle, long& total) const;
  bool getProcessCPUStats(long& proc_ticks) const;
  void updateDiagnosticsCounters(const rclcpp::Time& now);
  void drawTransparentRect(cv::Mat& image, const cv::Rect& rect, const cv::Scalar& color, double alpha) const;

  void imageCallback(sensor_msgs::msg::Image::UniquePtr msg);
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void processGrayFrame(
    const cv::Mat& detect_input,
    const cv::Mat* optional_color_source,
    const std_msgs::msg::Header& header,
    const std::chrono::steady_clock::time_point& callback_start);

  void drawLatencyOverlay(cv::Mat& image);
  bool acceptPose(const tf2::Vector3& tvec, std::string& reject_reason);
  void publishTarget(
    const std_msgs::msg::Header& header,
    const tf2::Vector3& tvec,
    const tf2::Matrix3x3& rotation,
    int32_t tag_id);
  void publishTrackerStateOnly(const std_msgs::msg::Header& header);
};  // class ArucoFractalTracker
}  // namespace fractal_tracker

#endif  // PRECISION_LANDING__ARUCO_FRACTAL_TRACKER_NODE_HPP_