#include "precision_landing/detect_node.hpp"
#include "precision_landing/cv_bridge_helper.hpp"

#include <opencv2/opencv.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace precision_landing
{

namespace
{
constexpr int kAcquireFrames = 5;
constexpr int kJumpResetFrames = 4;
constexpr int kLostFrames = 8;

void drawText(cv::Mat & img, const std::string & text, const cv::Point & pt)
{
  cv::putText(img, text, pt, cv::FONT_HERSHEY_PLAIN, 1.1, cv::Scalar(255, 255, 255), 3, cv::LINE_AA);
  cv::putText(img, text, pt, cv::FONT_HERSHEY_PLAIN, 1.1, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
}
}  // namespace

DetectNode::DetectNode(const rclcpp::NodeOptions & options)
: Node("detect_node", options)
{
  const auto cfg = this->declare_parameter<std::string>("marker_configuration", "config/custom_fractal.yml");
  marker_size_ = this->declare_parameter<double>("marker_size", 0.50);
  min_z_ = this->declare_parameter<double>("min_tracking_z", 0.15);
  max_z_ = this->declare_parameter<double>("max_tracking_z", 20.0);
  max_jump_ = this->declare_parameter<double>("max_pose_jump_m", 2.0);
  publish_annotated_ = this->declare_parameter<bool>("publish_annotated_image", true);

  if (cfg.empty()) {
    throw std::invalid_argument("marker_configuration parameter is empty");
  }
  detector_.setConfiguration(cfg);

  // Fallback intrinsics (1280x720, HFOV 81 deg) until CameraInfo arrives.
  cv::Mat K = (cv::Mat_<double>(3, 3) << 749.338, 0.0, 640.0, 0.0, 749.338, 360.0, 0.0, 0.0, 1.0);
  aruco::CameraParameters cam;
  cam.setParams(K, cv::Mat::zeros(5, 1, CV_64F), cv::Size(1280, 720));
  detector_.setParams(cam, marker_size_);

  const auto qos = rclcpp::SensorDataQoS();
  info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "camera_info_topic", qos, std::bind(&DetectNode::onCameraInfo, this, std::placeholders::_1));
  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "image_input_topic", qos, std::bind(&DetectNode::onImage, this, std::placeholders::_1));
  target_pub_ = this->create_publisher<dib_msgs::msg::LandingTarget6D>("target_output_topic", 10);
  image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("image_output_topic", 10);
  last_log_ = this->get_clock()->now();

  RCLCPP_INFO(this->get_logger(), "DetectNode ready: cfg=%s size=%.3fm z=[%.2f,%.2f] jump=%.2fm",
    cfg.c_str(), marker_size_, min_z_, max_z_, max_jump_);
}

void DetectNode::onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  auto near = [](double a, double b) { return std::abs(a - b) <= 1e-6; };
  if (info_ready_ && msg->width == last_info_.width && msg->height == last_info_.height &&
    std::equal(msg->k.begin(), msg->k.end(), last_info_.k.begin(), near) &&
    msg->d.size() == last_info_.d.size() &&
    std::equal(msg->d.begin(), msg->d.end(), last_info_.d.begin(), near))
  {
    return;
  }
  cv::Mat K(3, 3, CV_64F, const_cast<double *>(msg->k.data()));
  cv::Mat D(static_cast<int>(msg->d.size()), 1, CV_64F, const_cast<double *>(msg->d.data()));
  aruco::CameraParameters cam;
  cam.setParams(K.clone(), D.clone(), cv::Size(msg->width, msg->height));
  if (!cam.isValid()) {
    RCLCPP_ERROR(this->get_logger(), "Ignoring invalid CameraInfo (%ux%u)", msg->width, msg->height);
    return;
  }
  detector_.setParams(cam, marker_size_);
  last_info_ = *msg;
  info_ready_ = true;
}

void DetectNode::onImage(const sensor_msgs::msg::Image::SharedPtr msg)
{
  const auto t0 = std::chrono::steady_clock::now();
  const auto now = this->get_clock()->now();
  cv::Mat img;
  try {
    img = imageMsgToMat(msg);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Image convert failed: %s", e.what());
    return;
  }

  const bool want_img = publish_annotated_ && image_pub_->get_subscription_count() > 0;
  std::string status = "NOT FOUND";

  if (detector_.detect(img)) {
    const auto markers = detector_.getMarkers();
    if (want_img) {
      detector_.drawMarkers(img);
      for (auto m : markers) { m.draw(img, cv::Scalar(255, 255, 255), 2); }
      detector_.draw2d(img);
    }

    if (detector_.poseEstimation()) {
      const cv::Mat tvec = detector_.getTvec();
      cv::Mat R;
      cv::Rodrigues(detector_.getRvec(), R);
      if (want_img) { detector_.draw3d(img); }

      const tf2::Matrix3x3 rot(
        R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
        R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
        R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
      const tf2::Vector3 t(tvec.at<double>(0, 0), tvec.at<double>(1, 0), tvec.at<double>(2, 0));

      std::string reason;
      if (acceptPose(t, reason)) {
        double r = 0.0, p = 0.0, y = 0.0;
        rot.getRPY(r, p, y);  // Exact ZYX Euler RPY for control_node reconstruction.
        dib_msgs::msg::LandingTarget6D out;
        out.header = msg->header;
        out.x = t.x(); out.y = t.y(); out.z = t.z();
        out.roll = r; out.pitch = p; out.yaw = y;
        out.state = state_;
        out.tag_id = markers.empty() ? 0 : markers.front().id;
        target_pub_->publish(out);
      } else {
        publishEmpty(msg->header);  // acceptPose() already updated bad_cnt_ and state_.
      }

      if (want_img) {
        std::string ids;
        for (size_t i = 0; i < markers.size(); ++i) { ids += (i ? "," : "") + std::to_string(markers[i].id); }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        status = cv::format("DIST=%.2fm | IDs=%s | %.1fms%s",
          t.length(), ids.c_str(), ms, reason.empty() ? "" : (" [" + reason + "]").c_str());
      }
      if ((now - last_log_).seconds() >= 1.0) {
        RCLCPP_INFO(this->get_logger(), "t=[%.2f,%.2f,%.2f] state=%u %s",
          t.x(), t.y(), t.z(), state_, reason.empty() ? "OK" : reason.c_str());
        last_log_ = now;
      }
    } else {
      publishMiss(msg->header);
    }
  } else {
    publishMiss(msg->header);
  }

  if (!want_img) { return; }
  drawText(img, status, cv::Point(12, 24));
  try {
    const std::string enc = (img.channels() == 1) ? "mono8" : (msg->encoding == "rgb8" ? "rgb8" : "bgr8");
    image_pub_->publish(*matToImageMsg(img, msg->header, enc));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Annotated publish failed: %s", e.what());
  }
}

bool DetectNode::acceptPose(const tf2::Vector3 & t, std::string & reason)
{
  if (!std::isfinite(t.x()) || !std::isfinite(t.y()) || !std::isfinite(t.z())) reason = "non_finite";
  else if (t.z() < min_z_ || t.z() > max_z_) reason = "z_range";
  else if (have_last_ && (t - last_t_).length() > max_jump_) reason = "jump";

  if (reason.empty()) {
    bad_cnt_ = 0;
    last_t_ = t;
    have_last_ = true;
    state_ = (++good_cnt_ >= kAcquireFrames)
      ? dib_msgs::msg::LandingTarget6D::TRACKING : dib_msgs::msg::LandingTarget6D::SEARCHING;
    return true;
  }
  good_cnt_ = 0;
  if (++bad_cnt_ >= kJumpResetFrames) have_last_ = false;
  state_ = (bad_cnt_ >= kLostFrames)
    ? dib_msgs::msg::LandingTarget6D::LOST : dib_msgs::msg::LandingTarget6D::SEARCHING;
  return false;
}

void DetectNode::publishEmpty(const std_msgs::msg::Header & header)
{
  dib_msgs::msg::LandingTarget6D out;
  out.header = header;
  out.state = state_;
  out.tag_id = -1;
  target_pub_->publish(out);
}

void DetectNode::publishMiss(const std_msgs::msg::Header & header)
{
  good_cnt_ = 0;
  if (++bad_cnt_ >= kJumpResetFrames) have_last_ = false;
  if (bad_cnt_ >= kLostFrames) state_ = dib_msgs::msg::LandingTarget6D::LOST;
  else if (state_ == dib_msgs::msg::LandingTarget6D::TRACKING) state_ = dib_msgs::msg::LandingTarget6D::SEARCHING;
  publishEmpty(header);
}

}  // namespace precision_landing

RCLCPP_COMPONENTS_REGISTER_NODE(precision_landing::DetectNode)
