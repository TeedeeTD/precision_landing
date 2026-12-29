#include "precision_landing/detect_node.hpp"
#include "precision_landing/cv_bridge_helper.hpp"

#include <opencv2/opencv.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

namespace precision_landing
{

namespace
{
constexpr int kAcquireFrames = 5;
constexpr int kJumpResetFrames = 4;
constexpr int kLostFrames = 8;
constexpr int kSmallIdProbePeriod = 10;

void drawText(cv::Mat & img, const std::string & text, const cv::Point & pt)
{
  cv::putText(img, text, pt, cv::FONT_HERSHEY_PLAIN, 1.1, cv::Scalar(255, 255, 255), 3, cv::LINE_AA);
  cv::putText(img, text, pt, cv::FONT_HERSHEY_PLAIN, 1.1, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
}

void drawHits(cv::Mat & img, const std::vector<dib::Hit> & hits)
{
  const std::array<cv::Scalar, 3> colors = {
    cv::Scalar(135, 240, 15), cv::Scalar(10, 168, 255), cv::Scalar(255, 70, 218)};
  for (const auto & v : hits) {
    const int t = std::clamp(cvRound(cv::norm(v.corners[0] - v.corners[1]) / 180.0), 2, 6);
    const cv::Scalar & c = colors[std::clamp(v.id, 0, 2)];
    for (int j = 0; j < 4; ++j) {
      cv::line(img, v.corners[j], v.corners[(j + 1) % 4], c, t, cv::LINE_AA);
    }
    cv::circle(img, v.corners[0], t + 3, c, -1, cv::LINE_AA);
    cv::drawMarker(img, v.center, cv::Scalar(255, 205, 0), cv::MARKER_CROSS, 16, 2);
    cv::Point a = v.corners[0];
    a.y = std::max(26, a.y - 10);
    const std::string label = "ID " + std::to_string(v.id);
    cv::putText(img, label, a, cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(10, 20, 30), 5, cv::LINE_AA);
    cv::putText(img, label, a, cv::FONT_HERSHEY_SIMPLEX, 0.75, c, 2, cv::LINE_AA);
  }
}

cv::Mat toGray(const cv::Mat & src, const std::string & encoding)
{
  if (encoding == "mono8") {
    return src;
  }
  cv::Mat gray;
  cv::cvtColor(src, gray, (encoding == "rgb8") ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
  return gray;
}

cv::Rect hitBbox(const dib::Hit & hit, const cv::Size & sz)
{
  float x0 = hit.corners[0].x, x1 = hit.corners[0].x;
  float y0 = hit.corners[0].y, y1 = hit.corners[0].y;
  for (int i = 1; i < 4; ++i) {
    x0 = std::min(x0, hit.corners[i].x);
    x1 = std::max(x1, hit.corners[i].x);
    y0 = std::min(y0, hit.corners[i].y);
    y1 = std::max(y1, hit.corners[i].y);
  }
  const int ix0 = static_cast<int>(std::floor(x0));
  const int iy0 = static_cast<int>(std::floor(y0));
  const int ix1 = static_cast<int>(std::ceil(x1));
  const int iy1 = static_cast<int>(std::ceil(y1));
  return cv::Rect(ix0, iy0, ix1 - ix0, iy1 - iy0) & cv::Rect(0, 0, sz.width, sz.height);
}

cv::Rect computeRoi(const cv::Rect & bbox, const cv::Size & sz)
{
  const int side = std::max(200, cvRound(2.5 * std::max(bbox.width, bbox.height)));
  const int cx = bbox.x + bbox.width / 2;
  const int cy = bbox.y + bbox.height / 2;
  return cv::Rect(cx - side / 2, cy - side / 2, side, side) & cv::Rect(0, 0, sz.width, sz.height);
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
  detector_ = std::make_unique<dib::Detector>(cfg);

  const auto qos = rclcpp::SensorDataQoS();
  info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "camera_info_topic", qos, std::bind(&DetectNode::onCameraInfo, this, std::placeholders::_1));
  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "image_input_topic", qos, std::bind(&DetectNode::onImage, this, std::placeholders::_1));
  target_pub_ = this->create_publisher<dib_msgs::msg::LandingTarget6D>("target_output_topic", 10);
  image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("image_output_topic", 10);
  proc_time_pub_ = this->create_publisher<std_msgs::msg::Float32>("proc_time_topic", 10);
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
  if (msg->width == 0 || msg->height == 0 ||
    !std::isfinite(msg->k[0]) || !std::isfinite(msg->k[4]) ||
    msg->k[0] <= 0.0 || msg->k[4] <= 0.0)
  {
    RCLCPP_ERROR(this->get_logger(), "Ignoring invalid CameraInfo (%ux%u)", msg->width, msg->height);
    return;
  }
  const cv::Matx33d K_new(
    msg->k[0], msg->k[1], msg->k[2],
    msg->k[3], msg->k[4], msg->k[5],
    msg->k[6], msg->k[7], msg->k[8]);
  const bool distorted = std::any_of(msg->d.begin(), msg->d.end(),
    [](double v) { return std::abs(v) > 1e-9; });
  if (distorted) {
    cv::Mat K_mat(K_new);
    cv::Mat D_mat(static_cast<int>(msg->d.size()), 1, CV_64F, const_cast<double *>(msg->d.data()));
    cv::initUndistortRectifyMap(
      K_mat, D_mat, cv::Mat(), K_mat,
      cv::Size(static_cast<int>(msg->width), static_cast<int>(msg->height)),
      CV_16SC2, map1_, map2_);
    has_distortion_ = true;
  } else {
    has_distortion_ = false;
    map1_.release();
    map2_.release();
  }
  K_ = K_new;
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
  cv::Mat vis;
  if (want_img) {
    if (has_distortion_ && map1_.size() == img.size()) {
      cv::remap(img, vis, map1_, map2_, cv::INTER_LINEAR);
    } else {
      vis = img.clone();
    }
  }
  std::string status = "NOT FOUND";

  std::vector<dib::Hit> hits;
  auto resetRoi = [&]() {
    has_roi_ = false;
    last_tag_id_ = -1;
    small_id_frames_ = 0;
  };
  try {
    const cv::Rect roi = has_roi_ ? computeRoi(last_bbox_, img.size()) : cv::Rect();
    const bool roi_valid =
      has_roi_ && roi.width >= 200 && roi.height >= 200 &&
      roi.area() < 0.60 * img.cols * img.rows;
    bool probe_full = false;
    if (roi_valid && last_tag_id_ > 0) {
      if (++small_id_frames_ >= kSmallIdProbePeriod) {
        probe_full = true;
        small_id_frames_ = 0;
      }
    } else {
      small_id_frames_ = 0;
    }
    const bool use_roi = roi_valid && !probe_full;
    auto shiftHits = [&](const cv::Point & off) {
      const cv::Point2f dp(static_cast<float>(off.x), static_cast<float>(off.y));
      for (auto & h : hits) {
        for (auto & c : h.corners) { c += dp; }
        h.center += dp;
      }
    };

    if (has_distortion_ && map1_.size() == img.size()) {
      cv::Mat gray = toGray(img, msg->encoding);
      if (use_roi) {
        cv::Mat undist_roi;
        cv::remap(gray, undist_roi, map1_(roi), map2_(roi), cv::INTER_LINEAR);
        hits = detector_->detect(undist_roi);
        if (!hits.empty()) {
          shiftHits(roi.tl());
        }
      }
      if (hits.empty()) {
        small_id_frames_ = 0;
        cv::Mat undist;
        cv::remap(gray, undist, map1_, map2_, cv::INTER_LINEAR);
        hits = detector_->detect(undist);
      }
    } else {
      if (use_roi) {
        hits = detector_->detect(toGray(img(roi), msg->encoding));
        if (!hits.empty()) {
          shiftHits(roi.tl());
        }
      }
      if (hits.empty()) {
        small_id_frames_ = 0;
        hits = detector_->detect(toGray(img, msg->encoding));
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Detector failed: %s", e.what());
    resetRoi();
    publishMiss(msg->header);
    return;
  }

  if (!hits.empty()) {
    if (want_img) {
      drawHits(vis, hits);
    }

    const dib::Hit * chosen = nullptr;
    dib::Pose pose{};
    for (const auto & h : hits) {
      try {
        pose = detector_->pose(h, K_, marker_size_);
        chosen = &h;
        break;
      } catch (const std::exception &) {
        continue;
      }
    }

    if (chosen != nullptr) {
      cv::Mat R;
      cv::Rodrigues(pose.rvec, R);
      if (want_img) {
        cv::drawFrameAxes(vis, K_, cv::noArray(), pose.rvec, pose.tvec, static_cast<float>(marker_size_ * 0.25));
      }

      const tf2::Matrix3x3 rot(
        R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
        R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
        R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
      const tf2::Vector3 t(pose.tvec[0], pose.tvec[1], pose.tvec[2]);

      std::string reason;
      if (acceptPose(t, reason)) {
        last_bbox_ = hitBbox(*chosen, img.size());
        has_roi_ = (last_bbox_.width > 0 && last_bbox_.height > 0);
        last_tag_id_ = chosen->id;
        if (chosen->id == 0) {
          small_id_frames_ = 0;
        }
        double r = 0.0, p = 0.0, y = 0.0;
        rot.getRPY(r, p, y);  // Exact ZYX Euler RPY for control_node reconstruction.
        dib_msgs::msg::LandingTarget6D out;
        out.header = msg->header;
        out.x = t.x(); out.y = t.y(); out.z = t.z();
        out.roll = r; out.pitch = p; out.yaw = y;
        out.state = state_;
        out.tag_id = chosen->id;
        target_pub_->publish(out);
      } else {
        resetRoi();
        publishEmpty(msg->header);  // acceptPose() already updated bad_cnt_ and state_.
      }

      if (want_img) {
        std::string ids;
        for (size_t i = 0; i < hits.size(); ++i) { ids += (i ? "," : "") + std::to_string(hits[i].id); }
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
      resetRoi();
      publishMiss(msg->header);
    }
  } else {
    resetRoi();
    publishMiss(msg->header);
  }

  const double proc_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  if (proc_time_pub_->get_subscription_count() > 0) {
    std_msgs::msg::Float32 pt_msg;
    pt_msg.data = static_cast<float>(proc_ms);
    proc_time_pub_->publish(pt_msg);
  }

  if (!want_img) { return; }
  drawText(vis, status, cv::Point(12, 24));
  try {
    const std::string enc = (vis.channels() == 1) ? "mono8" : (msg->encoding == "rgb8" ? "rgb8" : "bgr8");
    image_pub_->publish(*matToImageMsg(vis, msg->header, enc));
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
