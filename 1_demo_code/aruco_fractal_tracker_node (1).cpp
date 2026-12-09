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

#include "precision_landing/aruco_fractal_tracker_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <utility>
#include <vector>

#include "precision_landing/cv_bridge_helper.hpp"
#include <opencv2/opencv.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

namespace fractal_tracker
{

ArucoFractalTracker::ArucoFractalTracker(const rclcpp::NodeOptions& options)
  : Node("aruco_fractal_tracker", options)
{
  this->declare_parameter<std::string>("marker_configuration", "");
  this->declare_parameter<double>("marker_size", 0.5);
  this->declare_parameter<double>("min_tracking_z", 0.15);
  this->declare_parameter<double>("max_tracking_z", 12.0);
  this->declare_parameter<double>("max_pose_jump_m", 2.0);
  this->declare_parameter<int>("acquire_good_frames", 5);
  this->declare_parameter<int>("lost_bad_frames", 3);
  this->declare_parameter<bool>("show_latency_overlay", true);
  this->declare_parameter<double>("latency_warn_ms", 100.0);
  this->declare_parameter<bool>("enable_morphology", true);
  this->declare_parameter<int>("morphology_kernel_size", 5);
  this->declare_parameter<double>("camera_x_to_body_east_sign", -1.0);
  this->declare_parameter<double>("camera_y_to_body_north_sign", 1.0);
  this->declare_parameter<double>("camera_offset_x", 0.1517);
  this->declare_parameter<double>("camera_offset_y", 0.0);
  this->declare_parameter<std::string>("box_telemetry_topic", "/b1/telemetry");

#ifdef HAVE_JETSON_NVMM_VPI
  constexpr bool kDefaultUseSiyiNvmm = true;
#else
  constexpr bool kDefaultUseSiyiNvmm = false;
#endif
  this->declare_parameter<bool>("use_siyi_rtsp_nvmm", kDefaultUseSiyiNvmm);
  this->declare_parameter<std::string>("siyi_rtsp_url", "rtsp://192.168.144.25:8554/main.264");
  this->declare_parameter<std::string>("siyi_rtsp_codec", "h264");
  this->declare_parameter<std::string>("siyi_rtsp_protocol", "udp");
  this->declare_parameter<int>("siyi_rtsp_latency_ms", 15);
  this->declare_parameter<std::string>("siyi_frame_id", "siyi_a8_optical_frame");
  this->declare_parameter<double>("siyi_stamp_offset_ms", 0.0);

  const auto marker_configuration = this->get_parameter("marker_configuration").get_value<std::string>();
  marker_size_ = this->get_parameter("marker_size").get_value<double>();
  min_tracking_z_ = this->get_parameter("min_tracking_z").as_double();
  max_tracking_z_ = this->get_parameter("max_tracking_z").as_double();
  max_pose_jump_m_ = this->get_parameter("max_pose_jump_m").as_double();
  acquire_good_frames_ = this->get_parameter("acquire_good_frames").as_int();
  lost_bad_frames_ = this->get_parameter("lost_bad_frames").as_int();
  show_latency_overlay_ = this->get_parameter("show_latency_overlay").as_bool();
  latency_warn_ms_ = this->get_parameter("latency_warn_ms").as_double();
  enable_morphology_ = this->get_parameter("enable_morphology").as_bool();
  morphology_kernel_size_ = this->get_parameter("morphology_kernel_size").as_int();
  camera_x_to_east_sign_ = this->get_parameter("camera_x_to_body_east_sign").as_double();
  camera_y_to_north_sign_ = this->get_parameter("camera_y_to_body_north_sign").as_double();
  camera_offset_x_ = this->get_parameter("camera_offset_x").as_double();
  camera_offset_y_ = this->get_parameter("camera_offset_y").as_double();
  const auto box_telemetry_topic = this->get_parameter("box_telemetry_topic").as_string();

  use_siyi_rtsp_nvmm_ = this->get_parameter("use_siyi_rtsp_nvmm").as_bool();
  siyi_rtsp_url_ = this->get_parameter("siyi_rtsp_url").as_string();
  siyi_rtsp_codec_ = this->get_parameter("siyi_rtsp_codec").as_string();
  siyi_rtsp_protocol_ = this->get_parameter("siyi_rtsp_protocol").as_string();
  siyi_rtsp_latency_ms_ = static_cast<int>(this->get_parameter("siyi_rtsp_latency_ms").as_int());
  siyi_frame_id_ = this->get_parameter("siyi_frame_id").as_string();
  siyi_stamp_offset_ms_ = this->get_parameter("siyi_stamp_offset_ms").as_double();

  // Pre-allocate morphology structuring element ONCE (avoids per-frame allocation)
  int ksize = (morphology_kernel_size_ % 2 == 0) ? morphology_kernel_size_ + 1 : morphology_kernel_size_;
  ksize = std::clamp(ksize, 3, 31);
  cpu_morph_kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(ksize, ksize));

#ifdef HAVE_JETSON_NVMM_VPI
  // VPI CUDA morphological filter supports odd kernel sizes up to 11x11
  vpi_ksize_ = std::clamp(ksize, 3, 11);
  vpi_morph_kernel_.assign(static_cast<size_t>(vpi_ksize_ * vpi_ksize_), 1);
  VPIStatus vpi_st = vpiStreamCreate(VPI_BACKEND_CUDA | VPI_BACKEND_CPU, &vpi_stream_);
  if (vpi_st != VPI_SUCCESS)
  {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to create VPI CUDA stream (%s); falling back to CPU morphology.",
      vpiStatusGetName(vpi_st));
    vpi_stream_ = nullptr;
  }
#endif

  detector_.setConfiguration(marker_configuration);

  // Set default/fallback SIYI A8 mini camera parameters (1280x720, HFOV: 81 deg / 1.4137 rad)
  cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
    749.338, 0.0, 640.0,
    0.0, 749.338, 360.0,
    0.0, 0.0, 1.0);
  cv::Mat dist_coeffs = cv::Mat::zeros(5, 1, CV_64F);
  cv::Size image_size(1280, 720);
  aruco::CameraParameters cam_params;
  cam_params.setParams(camera_matrix, dist_coeffs, image_size);
  detector_.setParams(cam_params, marker_size_);

  camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "camera_info_topic", 10, std::bind(&ArucoFractalTracker::cameraInfoCallback, this, std::placeholders::_1));

  image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("image_output_topic", 10);
  preprocessed_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("preprocessed_output_topic", 10);
  marker_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("poses_output_topic", 10);
  target_pub_ = this->create_publisher<dib_msgs::msg::LandingTarget6D>("target_output_topic", 10);

  rclcpp::QoS pose_qos(1);
  pose_qos.best_effort();
  pose_qos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
  uav_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/mavros/local_position/pose", pose_qos,
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_uav_pose_ = msg;
    });

  lander_state_sub_ = this->create_subscription<std_msgs::msg::String>(
    "/lander/state", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_lander_state_ = msg->data;
    });

  box_telemetry_sub_ = this->create_subscription<dib_msgs::msg::BoxTelemetry>(
    box_telemetry_topic, 10,
    [this](const dib_msgs::msg::BoxTelemetry::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_box_yaw_ = static_cast<double>(msg->box_info.yaw);
      last_box_yaw_valid_ = std::isfinite(last_box_yaw_);
    });

  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

  const auto now = this->get_clock()->now();
  last_no_detection_log_ = now;
  last_pose_log_ = now;
  last_pose_failed_log_ = now;
  last_latency_log_ = now;
  last_fps_time_ = now;

  getSystemCPUStats(last_sys_idle_, last_sys_total_);
  getProcessCPUStats(last_proc_ticks_);

  if (use_siyi_rtsp_nvmm_)
  {
#ifdef HAVE_JETSON_NVMM_VPI
    gst_init(nullptr, nullptr);
    rtsp_running_.store(true);
    rtsp_thread_ = std::thread(&ArucoFractalTracker::rtspNvmmCaptureLoop, this);
    RCLCPP_INFO(
      this->get_logger(),
      "Direct SIYI A8 Jetson NVDEC + VPI CUDA Zero-Copy mode ENABLED: url=%s codec=%s proto=%s latency=%dms",
      siyi_rtsp_url_.c_str(), siyi_rtsp_codec_.c_str(), siyi_rtsp_protocol_.c_str(), siyi_rtsp_latency_ms_);
#else
    RCLCPP_WARN(
      this->get_logger(),
      "use_siyi_rtsp_nvmm=true requested, but binary was built without HAVE_JETSON_NVMM_VPI. "
      "Falling back to ROS 2 image_input_topic subscription.");
    use_siyi_rtsp_nvmm_ = false;
#endif
  }

  if (!use_siyi_rtsp_nvmm_)
  {
    // UniquePtr enables ROS 2 zero-copy intra-process transport inside ComposableNodeContainer
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "image_input_topic", rclcpp::SensorDataQoS(),
      std::bind(&ArucoFractalTracker::imageCallback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Subscribed to ROS 2 topic: image_input_topic (UniquePtr zero-copy ready)");
  }

  RCLCPP_INFO(
    this->get_logger(),
    "ArucoFractalTracker ready: marker_configuration=%s marker_size=%.3f "
    "quality_z=[%.2f, %.2f] max_jump=%.2fm acquire=%d lost=%d "
    "latency_overlay=%s warn=%.1fms",
    marker_configuration.c_str(), marker_size_,
    min_tracking_z_, max_tracking_z_, max_pose_jump_m_,
    acquire_good_frames_, lost_bad_frames_,
    show_latency_overlay_ ? "on" : "off", latency_warn_ms_);
}

ArucoFractalTracker::~ArucoFractalTracker()
{
  rtsp_running_.store(false);
  if (rtsp_thread_.joinable())
  {
    rtsp_thread_.join();
  }
#ifdef HAVE_JETSON_NVMM_VPI
  destroyVpiResources();
  if (vpi_stream_ != nullptr)
  {
    vpiStreamDestroy(vpi_stream_);
    vpi_stream_ = nullptr;
  }
#endif
}

#ifdef HAVE_JETSON_NVMM_VPI
void ArucoFractalTracker::destroyVpiResources()
{
  if (vpi_stream_ != nullptr)
  {
    vpiStreamSync(vpi_stream_);
  }
  for (auto& kv : nvmm_vpi_cache_)
  {
    if (kv.second != nullptr)
    {
      vpiImageDestroy(kv.second);
    }
  }
  nvmm_vpi_cache_.clear();

  if (vpi_gray_ != nullptr)
  {
    vpiImageDestroy(vpi_gray_);
    vpi_gray_ = nullptr;
  }
  if (vpi_morph_tmp_ != nullptr)
  {
    vpiImageDestroy(vpi_morph_tmp_);
    vpi_morph_tmp_ = nullptr;
  }
  if (vpi_morph_out_ != nullptr)
  {
    vpiImageDestroy(vpi_morph_out_);
    vpi_morph_out_ = nullptr;
  }
  vpi_alloc_w_ = 0;
  vpi_alloc_h_ = 0;
}

bool ArucoFractalTracker::ensureVpiBuffers(int width, int height)
{
  if (vpi_stream_ == nullptr || width <= 0 || height <= 0)
  {
    return false;
  }
  if (width == vpi_alloc_w_ && height == vpi_alloc_h_ && vpi_gray_ != nullptr)
  {
    return true;
  }

  destroyVpiResources();

  const uint64_t flags = VPI_BACKEND_CUDA | VPI_BACKEND_CPU;
  if (vpiImageCreate(width, height, VPI_IMAGE_FORMAT_U8, flags, &vpi_gray_) != VPI_SUCCESS ||
      vpiImageCreate(width, height, VPI_IMAGE_FORMAT_U8, flags, &vpi_morph_tmp_) != VPI_SUCCESS ||
      vpiImageCreate(width, height, VPI_IMAGE_FORMAT_U8, flags, &vpi_morph_out_) != VPI_SUCCESS)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to allocate VPI Unified Memory buffers (%dx%d)", width, height);
    destroyVpiResources();
    return false;
  }

  vpi_alloc_w_ = width;
  vpi_alloc_h_ = height;
  RCLCPP_INFO(
    this->get_logger(),
    "Allocated Jetson Unified Memory VPI buffers (%dx%d U8, zero-copy CUDA <-> CPU)",
    width, height);
  return true;
}

std::string ArucoFractalTracker::buildSiyiGstreamerPipeline() const
{
  const bool is_h265 = (siyi_rtsp_codec_ == "h265" || siyi_rtsp_codec_ == "H265" || siyi_rtsp_codec_ == "hevc");
  const std::string depay_parse = is_h265 ? "rtph265depay ! h265parse" : "rtph264depay ! h264parse";
  const std::string proto = (siyi_rtsp_protocol_ == "tcp" || siyi_rtsp_protocol_ == "TCP") ? "tcp" : "udp";
  const int latency = std::max(0, siyi_rtsp_latency_ms_);

  std::ostringstream oss;
  oss << "rtspsrc location=" << siyi_rtsp_url_
      << " latency=" << latency
      << " protocols=" << proto
      << " drop-on-latency=true ! "
      << depay_parse << " ! "
      << "nvv4l2decoder enable-max-performance=1 disable-dpb=true ! "
      << "nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! "
      << "appsink name=siyi_sink emit-signals=false max-buffers=1 drop=true sync=false";
  return oss.str();
}

void ArucoFractalTracker::rtspNvmmCaptureLoop()
{
  const std::string pipeline_desc = buildSiyiGstreamerPipeline();
  RCLCPP_INFO(this->get_logger(), "Starting SIYI A8 NVDEC pipeline: %s", pipeline_desc.c_str());

  while (rclcpp::ok() && rtsp_running_.load())
  {
    GError* err = nullptr;
    GstElement* pipeline = gst_parse_launch(pipeline_desc.c_str(), &err);
    if (pipeline == nullptr || err != nullptr)
    {
      RCLCPP_ERROR(
        this->get_logger(),
        "GStreamer parse failed: %s. Retrying in 1s...",
        err ? err->message : "unknown");
      if (err != nullptr)
      {
        g_error_free(err);
      }
      if (pipeline != nullptr)
      {
        gst_object_unref(pipeline);
      }
      std::this_thread::sleep_for(std::chrono::seconds(1));
      continue;
    }

    GstElement* sink = gst_bin_get_by_name(GST_BIN(pipeline), "siyi_sink");
    if (sink == nullptr)
    {
      RCLCPP_ERROR(this->get_logger(), "Could not find appsink 'siyi_sink' in pipeline.");
      gst_object_unref(pipeline);
      return;
    }

    gst_element_set_state(pipeline, GST_STATE_PLAYING);

    // Clear stale DMA-BUF FD wrappers whenever a new GStreamer session starts
    destroyVpiResources();

    while (rclcpp::ok() && rtsp_running_.load())
    {
      // Timeout 250 ms so node shutdown remains responsive even if camera cable disconnects
      GstSample* sample = gst_app_sink_try_pull_sample(GST_APP_SINK(sink), 250 * GST_MSECOND);
      if (sample == nullptr)
      {
        if (gst_app_sink_is_eos(GST_APP_SINK(sink)))
        {
          RCLCPP_WARN(this->get_logger(), "SIYI A8 RTSP stream reached EOS; reconnecting...");
          break;
        }
        continue;
      }

      const auto callback_start = std::chrono::steady_clock::now();
      rclcpp::Time frame_stamp = this->get_clock()->now();
      if (siyi_stamp_offset_ms_ > 0.0)
      {
        frame_stamp = frame_stamp - rclcpp::Duration::from_nanoseconds(
          static_cast<int64_t>(siyi_stamp_offset_ms_ * 1e6));
      }

      std_msgs::msg::Header header;
      header.stamp = frame_stamp;
      header.frame_id = siyi_frame_id_;

      GstBuffer* buffer = gst_sample_get_buffer(sample);
      GstMapInfo map{};
      if (buffer == nullptr || !gst_buffer_map(buffer, &map, GST_MAP_READ))
      {
        gst_sample_unref(sample);
        continue;
      }

      auto* surface = reinterpret_cast<NvBufSurface*>(map.data);
      if (surface == nullptr || surface->numFilled < 1)
      {
        gst_buffer_unmap(buffer, &map);
        gst_sample_unref(sample);
        continue;
      }

      const int width = static_cast<int>(surface->surfaceList[0].width);
      const int height = static_cast<int>(surface->surfaceList[0].height);

      bool handled_by_vpi = false;
      if (ensureVpiBuffers(width, height))
      {
        NvBufSurfaceMapParams buf_params{};
        int dmabuf_fd = -1;
        if (NvBufSurfaceGetMapParams(surface, 0, &buf_params) == 0 && buf_params.fd > 0)
        {
          dmabuf_fd = static_cast<int>(buf_params.fd);
        }
        else if (surface->surfaceList[0].bufferDesc > 0)
        {
          dmabuf_fd = static_cast<int>(surface->surfaceList[0].bufferDesc);
        }

        VPIImage wrapped_nvmm = nullptr;
        if (dmabuf_fd > 0)
        {
          auto it = nvmm_vpi_cache_.find(dmabuf_fd);
          if (it != nvmm_vpi_cache_.end())
          {
            wrapped_nvmm = it->second;
          }
          else
          {
            VPIImageData in_data{};
            in_data.bufferType = VPI_IMAGE_BUFFER_NVBUFFER;
            in_data.buffer.fd = dmabuf_fd;
            if (vpiImageCreateWrapper(&in_data, nullptr, VPI_BACKEND_CUDA, &wrapped_nvmm) == VPI_SUCCESS)
            {
              nvmm_vpi_cache_[dmabuf_fd] = wrapped_nvmm;
            }
          }
        }

        if (wrapped_nvmm != nullptr &&
            vpiSubmitConvertImageFormat(
              vpi_stream_, VPI_BACKEND_CUDA, wrapped_nvmm, vpi_gray_, nullptr) == VPI_SUCCESS)
        {
          VPIImage final_vpi = vpi_gray_;
          if (enable_morphology_)
          {
            if (vpiSubmitErode(
                  vpi_stream_, VPI_BACKEND_CUDA, vpi_gray_, vpi_morph_tmp_,
                  vpi_morph_kernel_.data(), vpi_ksize_, vpi_ksize_, VPI_BORDER_CLAMP) == VPI_SUCCESS &&
                vpiSubmitDilate(
                  vpi_stream_, VPI_BACKEND_CUDA, vpi_morph_tmp_, vpi_morph_out_,
                  vpi_morph_kernel_.data(), vpi_ksize_, vpi_ksize_, VPI_BORDER_CLAMP) == VPI_SUCCESS)
            {
              final_vpi = vpi_morph_out_;
            }
          }

          if (vpiStreamSync(vpi_stream_) == VPI_SUCCESS)
          {
            // Release NVDEC buffer immediately back to GStreamer ring pool while CPU runs FractalDetector!
            gst_buffer_unmap(buffer, &map);
            gst_sample_unref(sample);
            sample = nullptr;

            VPIImageData locked_out{};
            if (vpiImageLockData(
                  final_vpi, VPI_LOCK_READ, VPI_IMAGE_BUFFER_HOST_PITCH_LINEAR, &locked_out) == VPI_SUCCESS)
            {
              cv::Mat detect_input;
              if (vpiImageDataExportOpenCVMat(locked_out, &detect_input) == VPI_SUCCESS)
              {
                processGrayFrame(detect_input, nullptr, header, callback_start);
                handled_by_vpi = true;
              }
              vpiImageUnlock(final_vpi);
            }
          }
        }
      }

      // Zero-copy Plane-0 (NV12 Luma Y = 8-bit Grayscale) fallback if VPI NVBUFFER interop was skipped
      if (!handled_by_vpi && sample != nullptr)
      {
        if (NvBufSurfaceMap(surface, 0, 0, NVBUF_MAP_READ) == 0)
        {
          NvBufSurfaceSyncForCpu(surface, 0, 0);
          void* y_plane_ptr = surface->surfaceList[0].mappedAddr.addr[0];
          const size_t y_pitch = surface->surfaceList[0].pitch;
          if (y_plane_ptr != nullptr)
          {
            cv::Mat y_gray(height, width, CV_8UC1, y_plane_ptr, y_pitch);
            if (enable_morphology_)
            {
              cv::Mat morphed;
              cv::morphologyEx(y_gray, morphed, cv::MORPH_OPEN, cpu_morph_kernel_);
              processGrayFrame(morphed, nullptr, header, callback_start);
            }
            else
            {
              processGrayFrame(y_gray, nullptr, header, callback_start);
            }
          }
          NvBufSurfaceUnMap(surface, 0, 0);
        }
        gst_buffer_unmap(buffer, &map);
        gst_sample_unref(sample);
      }
    }

    gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(sink);
    gst_object_unref(pipeline);

    if (rclcpp::ok() && rtsp_running_.load())
    {
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}
#endif  // HAVE_JETSON_NVMM_VPI

void ArucoFractalTracker::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  bool update_needed = false;

  if (!camera_info_initialized_)
  {
    update_needed = true;
  }
  else if (msg->width != last_camera_info_.width || msg->height != last_camera_info_.height)
  {
    update_needed = true;
  }
  else
  {
    for (int i = 0; i < 9; ++i)
    {
      if (std::abs(msg->k[i] - last_camera_info_.k[i]) > 1e-6)
      {
        update_needed = true;
        break;
      }
    }
    if (!update_needed && msg->d.size() == last_camera_info_.d.size())
    {
      for (size_t i = 0; i < msg->d.size(); ++i)
      {
        if (std::abs(msg->d[i] - last_camera_info_.d[i]) > 1e-6)
        {
          update_needed = true;
          break;
        }
      }
    }
    else if (!update_needed)
    {
      update_needed = true;
    }
  }

  if (!update_needed)
  {
    return;
  }

  last_camera_info_ = *msg;
  camera_info_initialized_ = true;

  cv::Mat camera_matrix(3, 3, CV_64F);
  for (int i = 0; i < 9; ++i)
  {
    camera_matrix.at<double>(i / 3, i % 3) = msg->k[i];
  }

  cv::Mat dist_coeffs(static_cast<int>(msg->d.size()), 1, CV_64F);
  for (size_t i = 0; i < msg->d.size(); ++i)
  {
    dist_coeffs.at<double>(static_cast<int>(i), 0) = msg->d[i];
  }

  cv::Size image_size(static_cast<int>(msg->width), static_cast<int>(msg->height));

  aruco::CameraParameters cam_params;
  cam_params.setParams(camera_matrix, dist_coeffs, image_size);
  if (!cam_params.isValid())
  {
    RCLCPP_ERROR(this->get_logger(), "Received invalid CameraInfo parameters; ignoring.");
    return;
  }

  detector_.setParams(cam_params, marker_size_);

  RCLCPP_INFO(
    this->get_logger(),
    "CameraInfo updated: size=%ux%u fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
    msg->width, msg->height, msg->k[0], msg->k[4], msg->k[2], msg->k[5]);
}

void ArucoFractalTracker::imageCallback(sensor_msgs::msg::Image::UniquePtr msg)
{
  const auto callback_start = std::chrono::steady_clock::now();
  cv::Mat raw_image;
  try
  {
    // Wrap UniquePtr buffer without extra copy when mono8
    if (msg->encoding == "mono8" || msg->encoding == "8UC1")
    {
      raw_image = cv::Mat(
        static_cast<int>(msg->height), static_cast<int>(msg->width),
        CV_8UC1, msg->data.data(), msg->step);
    }
    else
    {
      auto shared_view = std::shared_ptr<sensor_msgs::msg::Image>(std::move(msg));
      raw_image = precision_landing::imageMsgToMat(shared_view);
      msg = std::make_unique<sensor_msgs::msg::Image>();
      msg->header = shared_view->header;
      msg->encoding = shared_view->encoding;
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Image conversion exception: " << e.what());
    return;
  }

  cv::Mat gray_input;
  if (raw_image.channels() == 3)
  {
    const int code = (msg->encoding == "rgb8") ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY;
    cv::cvtColor(raw_image, gray_input, code);
  }
  else
  {
    gray_input = raw_image;  // Zero-copy header view (removed unnecessary .clone())
  }

#ifdef HAVE_JETSON_NVMM_VPI
  if (enable_morphology_ && ensureVpiBuffers(gray_input.cols, gray_input.rows))
  {
    VPIImageData locked_in{};
    if (vpiImageLockData(vpi_gray_, VPI_LOCK_WRITE, VPI_IMAGE_BUFFER_HOST_PITCH_LINEAR, &locked_in) == VPI_SUCCESS)
    {
      cv::Mat vpi_in_mat;
      if (vpiImageDataExportOpenCVMat(locked_in, &vpi_in_mat) == VPI_SUCCESS)
      {
        gray_input.copyTo(vpi_in_mat);
      }
      vpiImageUnlock(vpi_gray_);

      if (vpiSubmitErode(
            vpi_stream_, VPI_BACKEND_CUDA, vpi_gray_, vpi_morph_tmp_,
            vpi_morph_kernel_.data(), vpi_ksize_, vpi_ksize_, VPI_BORDER_CLAMP) == VPI_SUCCESS &&
          vpiSubmitDilate(
            vpi_stream_, VPI_BACKEND_CUDA, vpi_morph_tmp_, vpi_morph_out_,
            vpi_morph_kernel_.data(), vpi_ksize_, vpi_ksize_, VPI_BORDER_CLAMP) == VPI_SUCCESS &&
          vpiStreamSync(vpi_stream_) == VPI_SUCCESS)
      {
        VPIImageData locked_out{};
        if (vpiImageLockData(
              vpi_morph_out_, VPI_LOCK_READ, VPI_IMAGE_BUFFER_HOST_PITCH_LINEAR, &locked_out) == VPI_SUCCESS)
        {
          cv::Mat morphed_zero_copy;
          if (vpiImageDataExportOpenCVMat(locked_out, &morphed_zero_copy) == VPI_SUCCESS)
          {
            const cv::Mat* color_ptr = (raw_image.channels() == 3) ? &raw_image : nullptr;
            processGrayFrame(morphed_zero_copy, color_ptr, msg->header, callback_start);
            vpiImageUnlock(vpi_morph_out_);
            return;
          }
          vpiImageUnlock(vpi_morph_out_);
        }
      }
    }
  }
#endif

  cv::Mat detect_input;
  if (enable_morphology_)
  {
    cv::morphologyEx(gray_input, detect_input, cv::MORPH_OPEN, cpu_morph_kernel_);
  }
  else
  {
    detect_input = gray_input;
  }

  const cv::Mat* color_ptr = (raw_image.channels() == 3) ? &raw_image : nullptr;
  processGrayFrame(detect_input, color_ptr, msg->header, callback_start);
}

void ArucoFractalTracker::updateDiagnosticsCounters(const rclcpp::Time& now)
{
  ++frame_count_;
  ++fps_frame_count_;
  const double elapsed = (now - last_fps_time_).seconds();
  if (elapsed >= 1.0)
  {
    current_fps_ = static_cast<double>(fps_frame_count_) / elapsed;
    fps_frame_count_ = 0;
    last_fps_time_ = now;

    long sys_idle = 0, sys_total = 0;
    if (getSystemCPUStats(sys_idle, sys_total))
    {
      const long total_diff = sys_total - last_sys_total_;
      const long idle_diff = sys_idle - last_sys_idle_;
      if (total_diff > 0)
      {
        system_cpu_usage_ = 100.0 * static_cast<double>(total_diff - idle_diff) / static_cast<double>(total_diff);
      }
      last_sys_total_ = sys_total;
      last_sys_idle_ = sys_idle;
    }

    long proc_ticks = 0;
    if (getProcessCPUStats(proc_ticks))
    {
      const long ticks_diff = proc_ticks - last_proc_ticks_;
      const long clk_tck = sysconf(_SC_CLK_TCK);
      const int num_cores = static_cast<int>(sysconf(_SC_NPROCESSORS_ONLN));
      if (clk_tck > 0 && num_cores > 0)
      {
        const double usage_single_core =
          100.0 * (static_cast<double>(ticks_diff) / static_cast<double>(clk_tck)) / elapsed;
        process_cpu_usage_ = usage_single_core / static_cast<double>(num_cores);
      }
      last_proc_ticks_ = proc_ticks;
    }
  }
}

void ArucoFractalTracker::processGrayFrame(
  const cv::Mat& detect_input,
  const cv::Mat* optional_color_source,
  const std_msgs::msg::Header& header,
  const std::chrono::steady_clock::time_point& callback_start)
{
  const auto now = this->get_clock()->now();

  if (preprocessed_image_pub_ && preprocessed_image_pub_->get_subscription_count() > 0)
  {
    try
    {
      preprocessed_image_pub_->publish(*precision_landing::matToImageMsg(detect_input, header, "mono8"));
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR_STREAM(this->get_logger(), "Error publishing preprocessed image: " << e.what());
    }
  }

  // Only render expensive anti-aliased HUD overlays when an external viewer subscribes!
  const bool need_debug_image = (image_pub_ && image_pub_->get_subscription_count() > 0);
  cv::Mat debug_image;
  if (need_debug_image)
  {
    if (optional_color_source != nullptr && !optional_color_source->empty())
    {
      debug_image = optional_color_source->clone();
    }
    else
    {
      cv::cvtColor(detect_input, debug_image, cv::COLOR_GRAY2BGR);
    }
  }

  std::unique_lock<std::mutex> lock(state_mutex_);
  updateDiagnosticsCounters(now);

  bool detected = false;
  bool marker_pose_valid = false;
  std::vector<aruco::Marker> markers;
  std::string ids_str;
  tf2::Vector3 tf2_translation(0.0, 0.0, 0.0);
  tf2::Matrix3x3 tf2_rot;
  tf2::Quaternion quat(0.0, 0.0, 0.0, 1.0);
  double marker_distance_m = 0.0;

  // detector_.detect() reads directly from Unified Memory pointer (0-copy!)
  // Pass const-cast reference safely because libaruco takes cv::Mat by value/header without mutating input pixels
  cv::Mat detect_view = detect_input;
  detected = detector_.detect(detect_view);

  if (detected)
  {
    markers = detector_.getMarkers();
    for (size_t i = 0; i < markers.size(); ++i)
    {
      if (i > 0) ids_str += ",";
      ids_str += std::to_string(markers[i].id);
    }
    last_detected_ids_str_ = ids_str.empty() ? "None" : ids_str;

    // Solve PnP ONCE per frame (eliminates duplicate poseEstimation() call in old HUD block)
    if (detector_.poseEstimation())
    {
      marker_pose_valid = true;
      cv::Mat tvec = detector_.getTvec();
      cv::Mat rvec = detector_.getRvec();

      cv::Mat rmatrix;
      cv::Rodrigues(rvec, rmatrix);
      tf2_rot.setValue(
        rmatrix.at<double>(0, 0), rmatrix.at<double>(0, 1), rmatrix.at<double>(0, 2),
        rmatrix.at<double>(1, 0), rmatrix.at<double>(1, 1), rmatrix.at<double>(1, 2),
        rmatrix.at<double>(2, 0), rmatrix.at<double>(2, 1), rmatrix.at<double>(2, 2));

      tf2_translation.setValue(tvec.at<double>(0, 0), tvec.at<double>(1, 0), tvec.at<double>(2, 0));
      tf2_rot.getRotation(quat);
      marker_distance_m = tf2_translation.length();
      last_marker_distance_ = marker_distance_m;
      last_marker_distance_valid_ = true;

      std::string reject_reason;
      const bool pose_accepted = acceptPose(tf2_translation, reject_reason);

      geometry_msgs::msg::PoseStamped pose;
      pose.header = header;
      pose.pose.position.x = tf2_translation.x();
      pose.pose.position.y = tf2_translation.y();
      pose.pose.position.z = tf2_translation.z();
      pose.pose.orientation.x = quat.getX();
      pose.pose.orientation.y = quat.getY();
      pose.pose.orientation.z = quat.getZ();
      pose.pose.orientation.w = quat.getW();

      marker_pose_pub_->publish(pose);
      ++detection_count_;
      publishTarget(header, tf2_translation, tf2_rot, markers.empty() ? 0 : markers.front().id);

      geometry_msgs::msg::TransformStamped transform;
      transform.header = header;
      transform.child_frame_id = "marker_frame";
      transform.transform.translation.x = tf2_translation.x();
      transform.transform.translation.y = tf2_translation.y();
      transform.transform.translation.z = tf2_translation.z();
      transform.transform.rotation.x = quat.getX();
      transform.transform.rotation.y = quat.getY();
      transform.transform.rotation.z = quat.getZ();
      transform.transform.rotation.w = quat.getW();
      tf_broadcaster_->sendTransform(transform);

      if ((now - last_pose_log_).seconds() >= 1.0)
      {
        RCLCPP_INFO(
          this->get_logger(),
          "Fractal marker detected: frames=%zu detections=%zu state=%u accepted=%s "
          "tvec=[%.2f, %.2f, %.2f] ids=[%s] proc=%.1fms%s%s",
          frame_count_, detection_count_,
          tracking_state_, pose_accepted ? "yes" : "no",
          tf2_translation.x(), tf2_translation.y(), tf2_translation.z(),
          ids_str.c_str(), last_processing_latency_ms_,
          reject_reason.empty() ? "" : " reject=",
          reject_reason.c_str());
        last_pose_log_ = now;
      }

      if (need_debug_image)
      {
        detector_.drawMarkers(debug_image);
        for (size_t i = 0; i < markers.size(); ++i)
        {
          markers[i].draw(debug_image, cv::Scalar(255, 255, 255), 2);
        }
        detector_.draw2d(debug_image);
        detector_.draw3d(debug_image);
      }
    }
    else
    {
      last_marker_distance_valid_ = false;
      publishTrackerStateOnly(header);
      if ((now - last_pose_failed_log_).seconds() >= 1.0)
      {
        RCLCPP_WARN(
          this->get_logger(),
          "Fractal marker found, but pose estimation failed: frames=%zu frame_id=%s",
          frame_count_, header.frame_id.c_str());
        last_pose_failed_log_ = now;
      }
      if (need_debug_image)
      {
        detector_.drawMarkers(debug_image);
        detector_.draw2d(debug_image);
      }
    }
  }
  else
  {
    last_marker_distance_valid_ = false;
    last_detected_ids_str_ = "None";
    publishTrackerStateOnly(header);
    if ((now - last_no_detection_log_).seconds() >= 2.0)
    {
      RCLCPP_WARN(
        this->get_logger(),
        "No fractal marker yet: frames=%zu image=%dx%d frame_id=%s",
        frame_count_, detect_input.cols, detect_input.rows, header.frame_id.c_str());
      last_no_detection_log_ = now;
    }
  }

  const auto callback_end = std::chrono::steady_clock::now();
  last_processing_latency_ms_ =
    std::chrono::duration<double, std::milli>(callback_end - callback_start).count();

  source_latency_valid_ = false;
  const rclcpp::Time input_stamp(header.stamp, this->get_clock()->get_clock_type());
  if (input_stamp.nanoseconds() > 0)
  {
    const double source_latency_ms = (this->get_clock()->now() - input_stamp).seconds() * 1000.0;
    if (source_latency_ms >= -1.0 && source_latency_ms < 60000.0)
    {
      last_source_latency_ms_ = source_latency_ms;
      source_latency_valid_ = true;
    }
  }

  if ((now - last_latency_log_).seconds() >= 1.0)
  {
    if (source_latency_valid_)
    {
      RCLCPP_INFO(
        this->get_logger(),
        "Tracker latency: source_to_tracker=%.1fms processing=%.1fms fps=%.1fHz cpu_node=%.1f%%",
        last_source_latency_ms_, last_processing_latency_ms_, current_fps_, process_cpu_usage_);
    }
    else
    {
      RCLCPP_INFO(
        this->get_logger(),
        "Tracker latency: processing=%.1fms fps=%.1fHz cpu_node=%.1f%%",
        last_processing_latency_ms_, current_fps_, process_cpu_usage_);
    }
    last_latency_log_ = now;
  }

  // Snapshot telemetry state and release mutex before optional debug HUD drawing
  const auto uav_pose_copy = last_uav_pose_;
  const std::string lander_state_copy = last_lander_state_;
  const bool box_yaw_valid_copy = last_box_yaw_valid_;
  const double box_yaw_copy = last_box_yaw_;
  lock.unlock();

  if (!need_debug_image)
  {
    return;
  }

  if (marker_pose_valid)
  {
    int base_line = 0;
    const int font_face = cv::FONT_HERSHEY_PLAIN;
    const double font_scale = 1.0;
    const int thickness = 1;
    const int line_height = cv::getTextSize("W", font_face, font_scale, thickness, &base_line).height + 5;

    cv::Point pos_text_pos(10, 10 + line_height);
    auto put_outlined = [&](cv::Point& pt, const std::string& txt) {
      cv::putText(debug_image, txt, pt, font_face, font_scale, cv::Scalar(255, 255, 255), 3, cv::LINE_AA);
      cv::putText(debug_image, txt, pt, font_face, font_scale, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
      pt.y += line_height;
    };

    put_outlined(pos_text_pos, "POSITION");
    put_outlined(pos_text_pos, cv::format("X=%.2f", tf2_translation.x()));
    put_outlined(pos_text_pos, cv::format("Y=%.2f", tf2_translation.y()));
    put_outlined(pos_text_pos, cv::format("Z=%.2f", tf2_translation.z()));
    put_outlined(pos_text_pos, cv::format("DIST=%.2fm", marker_distance_m));
    put_outlined(pos_text_pos, "IDs: " + ids_str);

    cv::Point ori_text_pos(debug_image.cols - 150, 10 + line_height);
    put_outlined(ori_text_pos, "ORIENTATION");
    put_outlined(ori_text_pos, cv::format("X=%.2f", quat.getX()));
    put_outlined(ori_text_pos, cv::format("Y=%.2f", quat.getY()));
    put_outlined(ori_text_pos, cv::format("Z=%.2f", quat.getZ()));
    put_outlined(ori_text_pos, cv::format("W=%.2f", quat.getW()));
  }
  else if (!detected)
  {
    cv::putText(debug_image, "NOT FOUND", cv::Point(20, 30), cv::FONT_HERSHEY_PLAIN, 1, cv::Scalar(255, 255, 255), 3, cv::LINE_AA);
    cv::putText(debug_image, "NOT FOUND", cv::Point(20, 30), cv::FONT_HERSHEY_PLAIN, 1, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
  }

  if (show_latency_overlay_)
  {
    drawLatencyOverlay(debug_image);
  }

  // Bottom-right ENU & Lander State HUD panel (reuses cached marker_pose_valid without re-running PnP)
  {
    const int font_face = cv::FONT_HERSHEY_SIMPLEX;
    const double font_scale = 0.55;
    const int thickness = 1;
    const int line_h = 22;
    const int margin = 10;
    const int panel_w = 400;
    const int panel_h = 8 * line_h + 12;
    const int panel_top = std::max(0, debug_image.rows - panel_h - margin);
    const int panel_left = std::max(0, debug_image.cols - panel_w - margin);

    drawTransparentRect(
      debug_image,
      cv::Rect(panel_left, panel_top, debug_image.cols - margin - panel_left, debug_image.rows - margin - panel_top),
      cv::Scalar(10, 10, 15), 0.65);

    cv::rectangle(
      debug_image,
      cv::Point(panel_left, panel_top),
      cv::Point(debug_image.cols - margin, debug_image.rows - margin),
      cv::Scalar(0, 220, 220), 1);

    cv::Point pos(panel_left + 10, panel_top + line_h);
    auto draw_text = [&](const std::string& text, const cv::Scalar& color = cv::Scalar(255, 255, 255)) {
      cv::putText(debug_image, text, pos, font_face, font_scale, color, thickness, cv::LINE_AA);
      pos.y += line_h;
    };

    draw_text("FLIGHT STATE: " + lander_state_copy, cv::Scalar(80, 220, 240));

    if (uav_pose_copy)
    {
      const double uav_x = uav_pose_copy->pose.position.x;
      const double uav_y = uav_pose_copy->pose.position.y;
      const double uav_z = uav_pose_copy->pose.position.z;

      tf2::Quaternion q(
        uav_pose_copy->pose.orientation.x,
        uav_pose_copy->pose.orientation.y,
        uav_pose_copy->pose.orientation.z,
        uav_pose_copy->pose.orientation.w);
      tf2::Matrix3x3 m(q);
      double roll = 0.0, pitch = 0.0, yaw = 0.0;
      m.getRPY(roll, pitch, yaw);

      constexpr double kPi = 3.14159265358979323846;
      draw_text(cv::format("UAV ENU: E=%.2f, N=%.2f, U=%.2f", uav_x, uav_y, uav_z));
      draw_text(cv::format("UAV YAW: %.1f deg", yaw * 180.0 / kPi));
      if (box_yaw_valid_copy)
      {
        const double delta_yaw = std::atan2(std::sin(box_yaw_copy - yaw), std::cos(box_yaw_copy - yaw));
        draw_text(
          cv::format("BOX YAW: %.1f deg | dYAW: %.1f deg", box_yaw_copy * 180.0 / kPi, delta_yaw * 180.0 / kPi),
          std::abs(delta_yaw) <= 5.0 * kPi / 180.0 ? cv::Scalar(80, 255, 80) : cv::Scalar(0, 200, 255));
      }
      else
      {
        draw_text("BOX YAW: N/A | dYAW: N/A", cv::Scalar(0, 150, 255));
      }

      if (marker_pose_valid)
      {
        const double marker_tx = tf2_translation.x();
        const double marker_ty = tf2_translation.y();
        const double marker_tz = tf2_translation.z();

        const double east_body = camera_x_to_east_sign_ * marker_tx;
        const double north_body = camera_y_to_north_sign_ * marker_ty;
        const double x_body = north_body + camera_offset_x_;
        const double y_body = -east_body + camera_offset_y_;

        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const double rel_east = x_body * c - y_body * s;
        const double rel_north = x_body * s + y_body * c;

        draw_text(cv::format("REL ENU: E=%.2f, N=%.2f", rel_east, rel_north), cv::Scalar(100, 255, 100));
        draw_text(cv::format("TGT ENU: E=%.2f, N=%.2f", uav_x + rel_east, uav_y + rel_north), cv::Scalar(100, 100, 255));
        draw_text(cv::format("MARKER DIST: %.2fm", marker_distance_m), cv::Scalar(100, 255, 255));
        draw_text(cv::format("CAM TVEC: [%.2f, %.2f, %.2f]", marker_tx, marker_ty, marker_tz));
      }
      else
      {
        draw_text("REL ENU: NO MARKER DETECTED", cv::Scalar(0, 0, 255));
        draw_text("TGT ENU: NO MARKER DETECTED", cv::Scalar(0, 0, 255));
        draw_text("MARKER DIST: N/A");
        draw_text("CAM TVEC: N/A");
      }
    }
    else
    {
      draw_text("UAV ENU: WAITING FOR MAVROS...", cv::Scalar(0, 150, 255));
      draw_text("UAV YAW: WAITING FOR MAVROS...", cv::Scalar(0, 150, 255));
      draw_text("BOX YAW: N/A | dYAW: N/A", cv::Scalar(0, 150, 255));
      draw_text("REL ENU: WAITING FOR MAVROS...");
      if (marker_pose_valid)
      {
        draw_text(cv::format("MARKER DIST: %.2fm", marker_distance_m), cv::Scalar(100, 255, 255));
        draw_text(cv::format("CAM TVEC: [%.2f, %.2f, %.2f]", tf2_translation.x(), tf2_translation.y(), tf2_translation.z()));
      }
      else
      {
        draw_text("MARKER DIST: N/A");
        draw_text("CAM TVEC: N/A");
      }
    }
  }

  try
  {
    image_pub_->publish(*precision_landing::matToImageMsg(debug_image, header, "bgr8"));
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Error publishing debug image: " << e.what());
  }
}

bool ArucoFractalTracker::acceptPose(
  const tf2::Vector3& tvec,
  std::string& reject_reason)
{
  const bool finite =
    std::isfinite(tvec.x()) && std::isfinite(tvec.y()) && std::isfinite(tvec.z());
  if (!finite)
  {
    reject_reason = "non_finite";
  }
  else if (tvec.z() < min_tracking_z_ || tvec.z() > max_tracking_z_)
  {
    reject_reason = "z_out_of_range";
  }
  else if (have_last_tvec_ && (tvec - last_tvec_).length() > max_pose_jump_m_)
  {
    reject_reason = "pose_jump";
  }

  const bool accepted = reject_reason.empty();
  if (accepted)
  {
    ++good_frame_count_;
    bad_frame_count_ = 0;
    last_tvec_ = tvec;
    have_last_tvec_ = true;
    tracking_state_ =
      good_frame_count_ >= acquire_good_frames_
        ? dib_msgs::msg::LandingTarget6D::TRACKING
        : dib_msgs::msg::LandingTarget6D::SEARCHING;
  }
  else
  {
    good_frame_count_ = 0;
    ++bad_frame_count_;
    if (bad_frame_count_ >= lost_bad_frames_)
    {
      tracking_state_ = dib_msgs::msg::LandingTarget6D::LOST;
      have_last_tvec_ = false;
    }
    else
    {
      tracking_state_ = dib_msgs::msg::LandingTarget6D::SEARCHING;
    }
  }
  return accepted;
}

void ArucoFractalTracker::publishTarget(
  const std_msgs::msg::Header& header,
  const tf2::Vector3& tvec,
  const tf2::Matrix3x3& rotation,
  int32_t tag_id)
{
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  rotation.getRPY(roll, pitch, yaw);

  // Compute Tag Yaw in drone body frame (FLU) avoiding Euler gimbal lock
  const double stable_yaw = std::atan2(-rotation[0][0], -rotation[1][0]);

  dib_msgs::msg::LandingTarget6D target;
  target.header = header;
  target.x = tvec.x();
  target.y = tvec.y();
  target.z = tvec.z();
  target.roll = roll;
  target.pitch = pitch;
  target.yaw = stable_yaw;
  target.state = tracking_state_;
  target.tag_id = tag_id;
  target_pub_->publish(target);
}

void ArucoFractalTracker::publishTrackerStateOnly(const std_msgs::msg::Header& header)
{
  good_frame_count_ = 0;
  ++bad_frame_count_;
  if (bad_frame_count_ >= lost_bad_frames_)
  {
    tracking_state_ = dib_msgs::msg::LandingTarget6D::LOST;
    have_last_tvec_ = false;
  }
  else if (tracking_state_ == dib_msgs::msg::LandingTarget6D::TRACKING)
  {
    tracking_state_ = dib_msgs::msg::LandingTarget6D::SEARCHING;
  }

  dib_msgs::msg::LandingTarget6D target;
  target.header = header;
  target.state = tracking_state_;
  target.tag_id = -1;
  target_pub_->publish(target);
}

bool ArucoFractalTracker::getSystemCPUStats(long& idle, long& total) const
{
  std::ifstream file("/proc/stat");
  if (!file.is_open())
    return false;
  std::string line;
  if (std::getline(file, line))
  {
    std::istringstream ss(line);
    std::string cpu;
    ss >> cpu;
    if (cpu == "cpu")
    {
      long user, nice, system, idle_time, iowait, irq, softirq, steal, guest, guest_nice;
      if (ss >> user >> nice >> system >> idle_time >> iowait >> irq >> softirq >> steal >> guest >> guest_nice)
      {
        idle = idle_time + iowait;
        total = user + nice + system + idle + irq + softirq + steal;
        return true;
      }
    }
  }
  return false;
}

bool ArucoFractalTracker::getProcessCPUStats(long& proc_ticks) const
{
  std::ifstream file("/proc/self/stat");
  if (!file.is_open())
    return false;
  std::string line;
  if (std::getline(file, line))
  {
    const size_t last_paren = line.rfind(')');
    if (last_paren == std::string::npos)
      return false;
    const std::string rest = line.substr(last_paren + 1);
    std::istringstream ss(rest);
    std::vector<std::string> tokens;
    std::string token;
    while (ss >> token)
    {
      tokens.push_back(token);
    }
    if (tokens.size() > 12)
    {
      try
      {
        const long utime = std::stol(tokens[11]);
        const long stime = std::stol(tokens[12]);
        proc_ticks = utime + stime;
        return true;
      }
      catch (...)
      {
        return false;
      }
    }
  }
  return false;
}

void ArucoFractalTracker::drawTransparentRect(
  cv::Mat& image, const cv::Rect& rect, const cv::Scalar& color, double alpha) const
{
  if (rect.x < 0 || rect.y < 0 || rect.x + rect.width > image.cols || rect.y + rect.height > image.rows)
    return;
  cv::Mat roi = image(rect);
  cv::Mat color_rect(roi.size(), roi.type(), color);
  cv::addWeighted(color_rect, alpha, roi, 1.0 - alpha, 0.0, roi);
}

void ArucoFractalTracker::drawLatencyOverlay(cv::Mat& image)
{
  const int font_face = cv::FONT_HERSHEY_SIMPLEX;
  const double font_scale = 0.55;
  const int thickness = 1;
  const int margin = 10;
  const int line_height = 22;
  const int panel_height = 4 * line_height + 12;
  const int panel_top = std::max(0, image.rows - panel_height - margin);
  const int panel_right = std::min(image.cols - margin, 520);

  drawTransparentRect(
    image,
    cv::Rect(margin, panel_top, panel_right - margin, image.rows - margin - panel_top),
    cv::Scalar(10, 10, 15), 0.65);
  cv::rectangle(
    image, cv::Point(margin, panel_top), cv::Point(panel_right, image.rows - margin),
    cv::Scalar(0, 220, 220), 1);

  std::string processing_text = cv::format("Detector processing: %.1f ms", last_processing_latency_ms_);
  if (last_processing_latency_ms_ > latency_warn_ms_)
  {
    processing_text += "  [WARN]";
  }
  const cv::Scalar processing_color =
    last_processing_latency_ms_ <= latency_warn_ms_
      ? cv::Scalar(80, 255, 80)
      : cv::Scalar(0, 80, 255);
  cv::putText(
    image, processing_text,
    cv::Point(margin + 8, panel_top + line_height),
    font_face, font_scale, processing_color, thickness, cv::LINE_AA);

  std::string source_text = use_siyi_rtsp_nvmm_
    ? "Source: SIYI A8 NVDEC -> VPI CUDA (0-copy)"
    : "Camera -> tracker: N/A (clock mismatch)";
  if (!use_siyi_rtsp_nvmm_ && source_latency_valid_)
  {
    source_text = cv::format("Camera -> tracker: %.1f ms", last_source_latency_ms_);
    if (last_source_latency_ms_ > latency_warn_ms_)
    {
      source_text += "  [WARN]";
    }
  }
  const cv::Scalar source_color = use_siyi_rtsp_nvmm_
    ? cv::Scalar(80, 255, 80)
    : (!source_latency_valid_
        ? cv::Scalar(0, 200, 255)
        : (last_source_latency_ms_ <= latency_warn_ms_
            ? cv::Scalar(80, 255, 80)
            : cv::Scalar(0, 80, 255)));
  cv::putText(
    image, source_text, cv::Point(margin + 8, panel_top + 2 * line_height),
    font_face, font_scale, source_color, thickness, cv::LINE_AA);

  const std::string info_text = cv::format(
    "FPS: %.1f Hz | CPU: %.1f%% (Sys) | %.1f%% (Node)",
    current_fps_, system_cpu_usage_, process_cpu_usage_);
  cv::putText(
    image, info_text, cv::Point(margin + 8, panel_top + 3 * line_height),
    font_face, font_scale, cv::Scalar(255, 255, 255), thickness, cv::LINE_AA);

  std::string dist_ids_text;
  cv::Scalar dist_ids_color;
  if (last_marker_distance_valid_)
  {
    dist_ids_text = cv::format("Marker Dist: %.2f m | IDs: %s", last_marker_distance_, last_detected_ids_str_.c_str());
    dist_ids_color = cv::Scalar(100, 255, 255);
  }
  else
  {
    dist_ids_text = "Marker Dist: N/A | IDs: None";
    dist_ids_color = cv::Scalar(150, 150, 150);
  }
  cv::putText(
    image, dist_ids_text, cv::Point(margin + 8, panel_top + 4 * line_height),
    font_face, font_scale, dist_ids_color, thickness, cv::LINE_AA);
}

}  // namespace fractal_tracker

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fractal_tracker::ArucoFractalTracker)