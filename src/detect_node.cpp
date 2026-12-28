#include "precision_landing/detect_node.hpp"
#include "precision_landing/cv_bridge_helper.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace precision_landing
{

DetectNode::DetectNode(const rclcpp::NodeOptions & options)
: Node("detect_node", options)
{
  const auto marker_configuration =
    declare_and_get<std::string>("marker_configuration", "config/custom_fractal.yml");
  marker_size_ = declare_and_get<double>("marker_size", 0.50);
  min_tracking_z_ = declare_and_get<double>("min_tracking_z", 0.15);
  max_tracking_z_ = declare_and_get<double>("max_tracking_z", 20.0);
  max_pose_jump_m_ = declare_and_get<double>("max_pose_jump_m", 2.0);
  acquire_good_frames_ = static_cast<int>(declare_and_get<int64_t>("acquire_good_frames", 8));
  lost_bad_frames_ = static_cast<int>(declare_and_get<int64_t>("lost_bad_frames", 10));
  publish_annotated_image_ = declare_and_get<bool>("publish_annotated_image", true);
  show_latency_overlay_ = declare_and_get<bool>("show_latency_overlay", true);
  latency_warn_ms_ = declare_and_get<double>("latency_warn_ms", 100.0);

  if (marker_configuration.empty()) {
    throw std::invalid_argument("marker_configuration parameter is empty");
  }
  detector_.setConfiguration(marker_configuration);

  // Fallback intrinsics (1280x720, HFOV 1.4137 rad / 81 deg) until CameraInfo arrives.
  cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
    749.338, 0.0, 640.0,
    0.0, 749.338, 360.0,
    0.0, 0.0, 1.0);
  cv::Mat dist_coeffs = cv::Mat::zeros(5, 1, CV_64F);
  aruco::CameraParameters cam_params;
  cam_params.setParams(camera_matrix, dist_coeffs, cv::Size(1280, 720));
  detector_.setParams(cam_params, marker_size_);

  auto sensor_qos = rclcpp::SensorDataQoS();
  camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "camera_info_topic", sensor_qos,
    std::bind(&DetectNode::cameraInfoCallback, this, std::placeholders::_1));
  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "image_input_topic", sensor_qos,
    std::bind(&DetectNode::imageCallback, this, std::placeholders::_1));

  image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("image_output_topic", 10);
  marker_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("poses_output_topic", 10);
  target_pub_ = this->create_publisher<dib_msgs::msg::LandingTarget6D>("target_output_topic", 10);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

  const auto now = this->get_clock()->now();
  last_fps_time_ = now;
  last_no_detection_log_ = now;
  last_pose_log_ = now;
  last_pose_failed_log_ = now;
  last_latency_log_ = now;

  RCLCPP_INFO(
    this->get_logger(),
    "DetectNode ready: config=%s size=%.3fm z=[%.2f, %.2f] jump=%.2fm acquire=%d lost=%d "
    "annotated=%s overlay=%s warn=%.1fms",
    marker_configuration.c_str(), marker_size_, min_tracking_z_, max_tracking_z_,
    max_pose_jump_m_, acquire_good_frames_, lost_bad_frames_,
    publish_annotated_image_ ? "on" : "off", show_latency_overlay_ ? "on" : "off",
    latency_warn_ms_);
}

void DetectNode::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  bool changed = !camera_info_initialized_ ||
    msg->width != last_camera_info_.width ||
    msg->height != last_camera_info_.height ||
    msg->d.size() != last_camera_info_.d.size();

  if (!changed) {
    for (int i = 0; i < 9 && !changed; ++i) {
      changed = std::abs(msg->k[i] - last_camera_info_.k[i]) > 1e-6;
    }
    for (size_t i = 0; i < msg->d.size() && !changed; ++i) {
      changed = std::abs(msg->d[i] - last_camera_info_.d[i]) > 1e-6;
    }
  }
  if (!changed) {
    return;
  }

  cv::Mat camera_matrix(3, 3, CV_64F);
  for (int i = 0; i < 9; ++i) {
    camera_matrix.at<double>(i / 3, i % 3) = msg->k[i];
  }
  cv::Mat dist_coeffs(static_cast<int>(msg->d.size()), 1, CV_64F);
  for (size_t i = 0; i < msg->d.size(); ++i) {
    dist_coeffs.at<double>(i, 0) = msg->d[i];
  }

  aruco::CameraParameters cam_params;
  cam_params.setParams(camera_matrix, dist_coeffs, cv::Size(msg->width, msg->height));
  if (!cam_params.isValid()) {
    RCLCPP_ERROR(this->get_logger(), "Ignoring invalid CameraInfo (%ux%u)", msg->width, msg->height);
    return;
  }

  detector_.setParams(cam_params, marker_size_);
  last_camera_info_ = *msg;
  camera_info_initialized_ = true;
  RCLCPP_INFO(
    this->get_logger(),
    "CameraInfo updated: %ux%u fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
    msg->width, msg->height, msg->k[0], msg->k[4], msg->k[2], msg->k[5]);
}

void DetectNode::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  const auto callback_start = std::chrono::steady_clock::now();
  const auto now = this->get_clock()->now();
  ++frame_count_;
  ++fps_frame_count_;

  const double elapsed = (now - last_fps_time_).seconds();
  if (elapsed >= 1.0) {
    current_fps_ = fps_frame_count_ / elapsed;
    fps_frame_count_ = 0;
    last_fps_time_ = now;
  }

  cv::Mat image;
  try {
    image = imageMsgToMat(msg);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Image conversion failed: %s", e.what());
    return;
  }

  const bool want_image = publish_annotated_image_ && image_pub_->get_subscription_count() > 0;
  bool dist_valid = false;
  double dist_m = 0.0;
  std::string ids_str = "None";

  if (detector_.detect(image)) {
    const std::vector<aruco::Marker> markers = detector_.getMarkers();
    if (!markers.empty()) {
      ids_str.clear();
      for (size_t i = 0; i < markers.size(); ++i) {
        if (i > 0) ids_str += ",";
        ids_str += std::to_string(markers[i].id);
      }
    }

    if (want_image) {
      detector_.drawMarkers(image);
      for (const auto & m : markers) {
        auto copy = m;
        copy.draw(image, cv::Scalar(255, 255, 255), 2);
      }
      detector_.draw2d(image);
    }

    if (detector_.poseEstimation()) {
      const cv::Mat tvec = detector_.getTvec();
      const cv::Mat rvec = detector_.getRvec();
      if (want_image) {
        detector_.draw3d(image);
      }

      cv::Mat rmatrix;
      cv::Rodrigues(rvec, rmatrix);
      const tf2::Matrix3x3 tf2_rot(
        rmatrix.at<double>(0, 0), rmatrix.at<double>(0, 1), rmatrix.at<double>(0, 2),
        rmatrix.at<double>(1, 0), rmatrix.at<double>(1, 1), rmatrix.at<double>(1, 2),
        rmatrix.at<double>(2, 0), rmatrix.at<double>(2, 1), rmatrix.at<double>(2, 2));
      const tf2::Vector3 tf2_translation(
        tvec.at<double>(0, 0), tvec.at<double>(1, 0), tvec.at<double>(2, 0));
      tf2::Quaternion quat;
      tf2_rot.getRotation(quat);

      dist_m = tf2_translation.length();
      dist_valid = true;

      std::string reject_reason;
      const bool pose_accepted = acceptPose(tf2_translation, reject_reason);

      if (pose_accepted) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg->header;
        pose.pose.position.x = tf2_translation.x();
        pose.pose.position.y = tf2_translation.y();
        pose.pose.position.z = tf2_translation.z();
        pose.pose.orientation.x = quat.getX();
        pose.pose.orientation.y = quat.getY();
        pose.pose.orientation.z = quat.getZ();
        pose.pose.orientation.w = quat.getW();
        marker_pose_pub_->publish(pose);

        ++detection_count_;
        publishTarget(msg->header, tf2_translation, tf2_rot, markers.empty() ? 0 : markers.front().id);

        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header = msg->header;
        tf_msg.child_frame_id = "marker_frame";
        tf_msg.transform.translation.x = tf2_translation.x();
        tf_msg.transform.translation.y = tf2_translation.y();
        tf_msg.transform.translation.z = tf2_translation.z();
        tf_msg.transform.rotation = pose.pose.orientation;
        tf_broadcaster_->sendTransform(tf_msg);
      } else {
        // acceptPose() already updated bad_frame_count_ and tracking_state_.
        dib_msgs::msg::LandingTarget6D rejected;
        rejected.header = msg->header;
        rejected.state = tracking_state_;
        rejected.tag_id = -1;
        target_pub_->publish(rejected);
      }

      if ((now - last_pose_log_).seconds() >= 1.0) {
        RCLCPP_INFO(
          this->get_logger(),
          "Detected: frames=%zu det=%zu state=%u accepted=%s tvec=[%.2f, %.2f, %.2f] ids=[%s]%s%s",
          frame_count_, detection_count_, tracking_state_, pose_accepted ? "yes" : "no",
          tf2_translation.x(), tf2_translation.y(), tf2_translation.z(), ids_str.c_str(),
          reject_reason.empty() ? "" : " reject=", reject_reason.c_str());
        last_pose_log_ = now;
      }

      if (want_image) {
        int base_line = 0;
        const int line_h = cv::getTextSize("W", cv::FONT_HERSHEY_PLAIN, 1, 1, &base_line).height + 5;
        auto put_outlined = [&](const std::string & text, cv::Point & pt) {
          cv::putText(image, text, pt, cv::FONT_HERSHEY_PLAIN, 1, cv::Scalar(255, 255, 255), 3, cv::LINE_AA);
          cv::putText(image, text, pt, cv::FONT_HERSHEY_PLAIN, 1, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
          pt.y += line_h;
        };

        cv::Point pt(10, 10 + line_h);
        put_outlined("POSITION", pt);
        put_outlined(cv::format("X=%.2f", tf2_translation.x()), pt);
        put_outlined(cv::format("Y=%.2f", tf2_translation.y()), pt);
        put_outlined(cv::format("Z=%.2f", tf2_translation.z()), pt);
        put_outlined(cv::format("DIST=%.2fm", dist_m), pt);
        put_outlined("IDs: " + ids_str, pt);
      }
    } else {
      publishTrackerStateOnly(msg->header);
      if ((now - last_pose_failed_log_).seconds() >= 1.0) {
        RCLCPP_WARN(
          this->get_logger(),
          "Marker found but pose estimation failed: frames=%zu frame_id=%s",
          frame_count_, msg->header.frame_id.c_str());
        last_pose_failed_log_ = now;
      }
    }
  } else {
    publishTrackerStateOnly(msg->header);
    if ((now - last_no_detection_log_).seconds() >= 2.0) {
      RCLCPP_WARN(
        this->get_logger(),
        "No fractal marker: frames=%zu image=%dx%d encoding=%s frame_id=%s",
        frame_count_, image.cols, image.rows, msg->encoding.c_str(), msg->header.frame_id.c_str());
      last_no_detection_log_ = now;
    }
    if (want_image) {
      cv::putText(image, "NOT FOUND", cv::Point(20, 30), cv::FONT_HERSHEY_PLAIN, 1, cv::Scalar(255, 255, 255), 3, cv::LINE_AA);
      cv::putText(image, "NOT FOUND", cv::Point(20, 30), cv::FONT_HERSHEY_PLAIN, 1, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
    }
  }

  last_processing_latency_ms_ =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - callback_start).count();

  source_latency_valid_ = false;
  const rclcpp::Time input_stamp(msg->header.stamp, this->get_clock()->get_clock_type());
  if (input_stamp.nanoseconds() > 0) {
    const double src_ms = (this->get_clock()->now() - input_stamp).seconds() * 1000.0;
    if (src_ms >= -1.0 && src_ms < 60000.0) {
      last_source_latency_ms_ = src_ms;
      source_latency_valid_ = true;
    }
  }

  if ((now - last_latency_log_).seconds() >= 1.0) {
    if (source_latency_valid_) {
      RCLCPP_INFO(
        this->get_logger(),
        "Latency: source_to_detect=%.1fms processing=%.1fms warn=%.1fms",
        last_source_latency_ms_, last_processing_latency_ms_, latency_warn_ms_);
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "Latency: source_to_detect=N/A processing=%.1fms",
        last_processing_latency_ms_);
    }
    last_latency_log_ = now;
  }

  if (!want_image) {
    return;
  }

  if (show_latency_overlay_) {
    drawLatencyOverlay(image, dist_valid, dist_m, ids_str);
  }

  try {
    const std::string out_encoding =
      (image.channels() == 1) ? "mono8" : (msg->encoding == "rgb8" ? "rgb8" : "bgr8");
    image_pub_->publish(*matToImageMsg(image, msg->header, out_encoding));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Debug image publish failed: %s", e.what());
  }
}

bool DetectNode::acceptPose(const tf2::Vector3 & tvec, std::string & reject_reason)
{
  const bool finite = std::isfinite(tvec.x()) && std::isfinite(tvec.y()) && std::isfinite(tvec.z());
  if (!finite) {
    reject_reason = "non_finite";
  } else if (tvec.z() < min_tracking_z_ || tvec.z() > max_tracking_z_) {
    reject_reason = "z_out_of_range";
  } else if (have_last_tvec_ && (tvec - last_tvec_).length() > max_pose_jump_m_) {
    reject_reason = "pose_jump";
  }

  if (reject_reason.empty()) {
    ++good_frame_count_;
    bad_frame_count_ = 0;
    last_tvec_ = tvec;
    have_last_tvec_ = true;
    tracking_state_ = good_frame_count_ >= acquire_good_frames_
      ? dib_msgs::msg::LandingTarget6D::TRACKING
      : dib_msgs::msg::LandingTarget6D::SEARCHING;
    return true;
  }

  good_frame_count_ = 0;
  ++bad_frame_count_;
  if (bad_frame_count_ >= lost_bad_frames_) {
    tracking_state_ = dib_msgs::msg::LandingTarget6D::LOST;
    have_last_tvec_ = false;
  } else {
    tracking_state_ = dib_msgs::msg::LandingTarget6D::SEARCHING;
  }
  return false;
}

void DetectNode::publishTarget(
  const std_msgs::msg::Header & header,
  const tf2::Vector3 & tvec,
  const tf2::Matrix3x3 & rotation,
  int32_t tag_id)
{
  // Publish exact ZYX Euler RPY so control_node reconstructs the identical quaternion.
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  rotation.getRPY(roll, pitch, yaw);

  dib_msgs::msg::LandingTarget6D target;
  target.header = header;
  target.x = tvec.x();
  target.y = tvec.y();
  target.z = tvec.z();
  target.roll = roll;
  target.pitch = pitch;
  target.yaw = yaw;
  target.state = tracking_state_;
  target.tag_id = tag_id;
  target_pub_->publish(target);
}

void DetectNode::publishTrackerStateOnly(const std_msgs::msg::Header & header)
{
  good_frame_count_ = 0;
  ++bad_frame_count_;
  if (bad_frame_count_ >= lost_bad_frames_) {
    tracking_state_ = dib_msgs::msg::LandingTarget6D::LOST;
    have_last_tvec_ = false;
  } else if (tracking_state_ == dib_msgs::msg::LandingTarget6D::TRACKING) {
    tracking_state_ = dib_msgs::msg::LandingTarget6D::SEARCHING;
  }

  dib_msgs::msg::LandingTarget6D target;
  target.header = header;
  target.state = tracking_state_;
  target.tag_id = -1;
  target_pub_->publish(target);
}

void DetectNode::drawLatencyOverlay(cv::Mat & image, bool dist_valid, double dist_m, const std::string & ids)
{
  const int margin = 10;
  const int line_h = 22;
  const int panel_h = 4 * line_h + 12;
  const int top = std::max(0, image.rows - panel_h - margin);
  const int right = std::min(image.cols - margin, 520);
  const cv::Rect rect(margin, top, right - margin, image.rows - margin - top);

  if (rect.width > 0 && rect.height > 0) {
    cv::Mat roi = image(rect);
    cv::Mat bg(roi.size(), roi.type(), cv::Scalar(10, 10, 15));
    cv::addWeighted(bg, 0.65, roi, 0.35, 0.0, roi);
    cv::rectangle(image, rect, cv::Scalar(0, 220, 220), 1);
  }

  auto put = [&](int row, const std::string & text, const cv::Scalar & color) {
    cv::putText(
      image, text, cv::Point(margin + 8, top + row * line_h),
      cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv::LINE_AA);
  };

  const bool proc_ok = last_processing_latency_ms_ <= latency_warn_ms_;
  put(1,
    cv::format("Detector processing: %.1f ms%s", last_processing_latency_ms_, proc_ok ? "" : " [WARN]"),
    proc_ok ? cv::Scalar(80, 255, 80) : cv::Scalar(0, 80, 255));

  if (source_latency_valid_) {
    const bool src_ok = last_source_latency_ms_ <= latency_warn_ms_;
    put(2,
      cv::format("Camera -> detect: %.1f ms%s", last_source_latency_ms_, src_ok ? "" : " [WARN]"),
      src_ok ? cv::Scalar(80, 255, 80) : cv::Scalar(0, 80, 255));
  } else {
    put(2, "Camera -> detect: N/A (clock mismatch)", cv::Scalar(0, 200, 255));
  }

  put(3, cv::format("FPS: %.1f Hz | State: %u", current_fps_, tracking_state_), cv::Scalar(255, 255, 255));
  put(4,
    dist_valid ? cv::format("Marker Dist: %.2f m | IDs: %s", dist_m, ids.c_str()) : "Marker Dist: N/A | IDs: None",
    dist_valid ? cv::Scalar(100, 255, 255) : cv::Scalar(150, 150, 150));
}

}  // namespace precision_landing

RCLCPP_COMPONENTS_REGISTER_NODE(precision_landing::DetectNode)
