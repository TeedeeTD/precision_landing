#include "precision_landing/control_node.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace precision_landing
{

ControlNode::ControlNode(const rclcpp::NodeOptions & options)
: Node("control_node", options)
{
  // Physical / mount
  camera_x_to_body_east_sign_ = declare_and_get<double>("camera_x_to_body_east_sign", 1.0);
  camera_y_to_body_north_sign_ = declare_and_get<double>("camera_y_to_body_north_sign", -1.0);
  camera_yaw_frame_ = declare_and_get<std::string>("camera_yaw_frame", "body");
  camera_offset_x_ = declare_and_get<double>("camera_offset_x", 0.157);
  camera_offset_y_ = declare_and_get<double>("camera_offset_y", 0.0);
  camera_offset_z_ = declare_and_get<double>("camera_offset_z", -0.15);
  camera_mount_roll_ = declare_and_get<double>("camera_mount_roll", 180.0);
  camera_mount_pitch_ = declare_and_get<double>("camera_mount_pitch", 0.0);
  camera_mount_yaw_ = declare_and_get<double>("camera_mount_yaw", -90.0);
  target_topic_ = declare_and_get<std::string>("target_topic", "/landing/target_camera");

  // Yaw control
  align_yaw_to_tag_ = declare_and_get<bool>("align_yaw_to_tag", true);
  tag_yaw_sign_ = declare_and_get<double>("tag_yaw_sign", 1.0);
  tag_yaw_offset_ = declare_and_get<double>("tag_yaw_offset", 0.0);
  yaw_slew_rate_ = declare_and_get<double>("yaw_slew_rate", 0.6);
  yaw_lock_samples_ = static_cast<int>(declare_and_get<int64_t>("yaw_lock_samples", 30));
  yaw_lock_alt_ = declare_and_get<double>("yaw_lock_alt", 7.0);
  yaw_lock_alt_2_ = declare_and_get<double>("yaw_lock_alt_2", 3.0);
  yaw_lock_timeout_ = declare_and_get<double>("yaw_lock_timeout", 10.0);
  yaw_lock_min_samples_ = static_cast<int>(declare_and_get<int64_t>("yaw_lock_min_samples", 10));

  // Mode / limits
  land_mode_ = static_cast<int>(declare_and_get<int64_t>("land_mode", 2));
  abort_alt_param_ = declare_and_get<double>("abort_alt", 0.3);
  final_alt_param_ = declare_and_get<double>("final_alt", 0.2);
  final_approach_timeout_ = declare_and_get<double>("final_approach_timeout", 8.0);
  final_descent_rate_ = declare_and_get<double>("final_descent_rate", 0.2);
  final_align_step_ = declare_and_get<double>("final_align_step", 0.05);

  // FSM constants
  ctrl_hz_ = std::max(1, static_cast<int>(declare_and_get<int64_t>("ctrl_hz", 30)));
  target_timeout_ = declare_and_get<double>("target_timeout", 5.0);
  tracking_confirm_ = static_cast<int>(declare_and_get<int64_t>("tracking_confirm", 10));
  align_confirm_ = static_cast<int>(declare_and_get<int64_t>("align_confirm", 10));
  align_timeout_ = declare_and_get<double>("align_timeout", 10.0);
  search_timeout_ = declare_and_get<double>("search_timeout", 10.0);
  max_search_ = static_cast<int>(declare_and_get<int64_t>("max_search", 3));
  hacc_rad_ = declare_and_get<double>("hacc_rad", 0.20);
  max_align_step_ = declare_and_get<double>("max_align_step", 0.45);
  max_descent_step_ = declare_and_get<double>("max_descent_step", 0.35);
  servo_gain_high_ = declare_and_get<double>("servo_gain_high", 0.20);
  servo_gain_low_ = declare_and_get<double>("servo_gain_low", 0.10);
  sp_vel_max_ = declare_and_get<double>("sp_vel_max", 1.1);
  sp_accel_max_ = declare_and_get<double>("sp_accel_max", 1.5);

  // Dynamic descent
  mpc_land_alt1_ = declare_and_get<double>("mpc_land_alt1", 12.0);
  mpc_land_alt2_ = declare_and_get<double>("mpc_land_alt2", 7.0);
  mpc_land_alt_crawl_ = declare_and_get<double>("mpc_land_alt_crawl", 2.0);
  mpc_z_vel_max_dn_ = declare_and_get<double>("mpc_z_vel_max_dn", 1.5);
  mpc_land_speed_ = declare_and_get<double>("mpc_land_speed", 0.7);
  mpc_land_crwl_ = declare_and_get<double>("mpc_land_crwl", 0.3);
  high_alt_ = declare_and_get<double>("high_alt", 8.0);
  low_alt_ = declare_and_get<double>("low_alt", 5.0);

  // Dynamic gates (align_r < desc_r)
  align_r_min_ = declare_and_get<double>("align_r_min", 0.12);
  align_r_max_ = declare_and_get<double>("align_r_max", 1.2);
  align_r_gain_ = declare_and_get<double>("align_r_gain", 0.09);
  align_r_bias_ = declare_and_get<double>("align_r_bias", 0.08);
  desc_r_min_ = declare_and_get<double>("desc_r_min", 0.15);
  desc_r_max_ = declare_and_get<double>("desc_r_max", 1.5);
  desc_r_gain_ = declare_and_get<double>("desc_r_gain", 0.12);
  desc_r_bias_ = declare_and_get<double>("desc_r_bias", 0.10);
  reject_r_min_ = declare_and_get<double>("reject_r_min", 1.0);
  reject_r_max_ = declare_and_get<double>("reject_r_max", 5.0);
  reject_r_gain_ = declare_and_get<double>("reject_r_gain", 0.50);

  // Losses & hold
  target_loss_grace_ = declare_and_get<double>("target_loss_grace", 1.5);
  low_alt_max_err_ = declare_and_get<double>("low_alt_max_err", 0.1);
  search_alt_ = declare_and_get<double>("search_alt", 10.0);
  search_alt_max_ = declare_and_get<double>("search_alt_max", 11.0);

  // MAVROS QoS profiles
  auto pose_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

  pub_sp_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/setpoint_position/local", 10);
  pub_state_ = this->create_publisher<std_msgs::msg::String>("/lander/state", 10);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  sub_pos_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/mavros/local_position/pose", pose_qos,
    std::bind(&ControlNode::on_pos, this, std::placeholders::_1));
  sub_target_ = this->create_subscription<dib_msgs::msg::LandingTarget6D>(
    target_topic_, 10,
    std::bind(&ControlNode::on_target, this, std::placeholders::_1));
  sub_state_ = this->create_subscription<mavros_msgs::msg::State>(
    "/mavros/state", state_qos,
    std::bind(&ControlNode::on_state, this, std::placeholders::_1));
  sub_ext_state_ = this->create_subscription<mavros_msgs::msg::ExtendedState>(
    "/mavros/extended_state", state_qos,
    std::bind(&ControlNode::on_ext_state, this, std::placeholders::_1));
  sub_waypoints_ = this->create_subscription<mavros_msgs::msg::WaypointList>(
    "/mavros/mission/waypoints", state_qos,
    std::bind(&ControlNode::on_waypoints, this, std::placeholders::_1));

  set_mode_client_ = this->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
  arm_client_ = this->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
  cmd_client_ = this->create_client<mavros_msgs::srv::CommandLong>("/mavros/cmd/command");
  param_get_client_ = this->create_client<mavros_msgs::srv::ParamGet>("/mavros/param/get");
  param_set_client_ = this->create_client<mavros_msgs::srv::ParamSet>("/mavros/param/set");
  wp_pull_client_ = this->create_client<mavros_msgs::srv::WaypointPull>("/mavros/mission/pull");

  loop_timer_ = this->create_wall_timer(
    std::chrono::duration<double>(1.0 / ctrl_hz_),
    std::bind(&ControlNode::control_loop, this));
  gimbal_timer_ = this->create_wall_timer(
    std::chrono::seconds(2),
    std::bind(&ControlNode::gimbal_tick, this));
  param_timer_ = this->create_wall_timer(
    std::chrono::seconds(3),
    std::bind(&ControlNode::query_px4_params, this));

  RCLCPP_INFO(
    this->get_logger(),
    "ControlNode ready: target_topic=%s ctrl_hz=%d land_mode=%d",
    target_topic_.c_str(), ctrl_hz_, land_mode_);
}

// ── Callbacks ─────────────────────────────────────────────

void ControlNode::on_pos(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  pos_enu_.setValue(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
  tf2::fromMsg(msg->pose.orientation, q_att_);

  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = msg->header.stamp;
  t.header.frame_id = "map";
  t.child_frame_id = "base_link";
  t.transform.translation.x = msg->pose.position.x;
  t.transform.translation.y = msg->pose.position.y;
  t.transform.translation.z = msg->pose.position.z;
  t.transform.rotation = msg->pose.orientation;
  tf_broadcaster_->sendTransform(t);

  const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
  history_.emplace_back(stamp, pos_enu_, q_att_);
  if (history_.size() > 150) {
    history_.pop_front();
  }
}

void ControlNode::on_state(const mavros_msgs::msg::State::SharedPtr msg)
{
  current_mode_ = msg->mode;
  armed_ = msg->armed;
  const bool was_connected = mavros_connected_;
  mavros_connected_ = msg->connected;

  if (msg->connected && !was_connected) {
    RCLCPP_INFO(this->get_logger(), "MAVROS connected — pulling waypoints...");
    pull_waypoints_immediately();
  }

  const bool was_landing = is_landing_;
  is_landing_ = (msg->mode == "AUTO.LAND");
  if (is_landing_ != was_landing) {
    RCLCPP_INFO(
      this->get_logger(), "Landing flag: %s (mode=%s)",
      is_landing_ ? "true" : "false", msg->mode.c_str());
    if (is_landing_) {
      pull_waypoints_immediately();
    }
  }
}

void ControlNode::on_ext_state(const mavros_msgs::msg::ExtendedState::SharedPtr msg)
{
  landed_state_ = msg->landed_state;
  if (!is_landing_ && msg->landed_state == mavros_msgs::msg::ExtendedState::LANDED_STATE_LANDING) {
    is_landing_ = true;
    RCLCPP_INFO(this->get_logger(), "Landing flag: true (landed_state=%d)", msg->landed_state);
    pull_waypoints_immediately();
  }
}

void ControlNode::on_waypoints(const mavros_msgs::msg::WaypointList::SharedPtr msg)
{
  waypoints_ = msg->waypoints;
  current_wp_seq_ = msg->current_seq;
  RCLCPP_INFO(
    this->get_logger(), "Waypoints updated: count=%zu active_seq=%u",
    msg->waypoints.size(), msg->current_seq);
}

void ControlNode::on_target(const dib_msgs::msg::LandingTarget6D::SharedPtr msg)
{
  // detect_node publishes tag_id=-1 when no marker is detected.
  if (msg->tag_id < 0 ||
    !std::isfinite(msg->x) || !std::isfinite(msg->y) || !std::isfinite(msg->z) ||
    !std::isfinite(msg->roll) || !std::isfinite(msg->pitch) || !std::isfinite(msg->yaw))
  {
    return;
  }

  ++tracking_count_;
  publish_static_transform(msg->header.frame_id);

  tf2::Quaternion q_tag_cam;
  q_tag_cam.setRPY(msg->roll, msg->pitch, msg->yaw);
  q_tag_cam.normalize();

  geometry_msgs::msg::PoseStamped pose_cam;
  pose_cam.header = msg->header;
  pose_cam.header.stamp = rclcpp::Time(0);
  pose_cam.pose.position.x = msg->x;
  pose_cam.pose.position.y = msg->y;
  pose_cam.pose.position.z = msg->z;
  pose_cam.pose.orientation = tf2::toMsg(q_tag_cam);

  bool tf_ok = false;
  double abs_x = 0.0, abs_y = 0.0, raw_pad_z = 0.0, world_yaw_sample = 0.0;
  tf2::Quaternion h_q(0.0, 0.0, 0.0, 1.0);

  try {
    const auto msg_map = tf_buffer_->transform(pose_cam, "map", tf2::durationFromSec(0.05));
    abs_x = msg_map.pose.position.x;
    abs_y = msg_map.pose.position.y;
    raw_pad_z = msg_map.pose.position.z;
    tf2::Quaternion q_tag_world;
    tf2::fromMsg(msg_map.pose.orientation, q_tag_world);
    world_yaw_sample = get_yaw(q_tag_world);
    tf_ok = true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(this->get_logger(), "TF2 transform to map failed: %s. Using manual fallback.", ex.what());
    const double cam_x = camera_x_to_body_east_sign_ * msg->x;
    const double cam_y = camera_y_to_body_north_sign_ * msg->y;
    const double t_time = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    tf2::Vector3 h_pos;
    std::tie(h_pos, h_q) = get_historical_state(t_time);
    const tf2::Vector3 rel = camera_to_enu(cam_x, cam_y, h_q);
    abs_x = h_pos.x() + rel.x();
    abs_y = h_pos.y() + rel.y();
    raw_pad_z = h_pos.z() - msg->z;

    // tf2::Quaternion order is (x, y, z, w); corresponds to camera RPY (180, 0, -90) deg.
    const tf2::Quaternion q_cam_body(0.7071067811865475, -0.7071067811865475, 0.0, 0.0);
    world_yaw_sample = get_yaw(h_q * q_cam_body * q_tag_cam);
  }

  const double rel_x = abs_x - pos_enu_.x();
  const double rel_y = abs_y - pos_enu_.y();
  const double rn = std::hypot(rel_x, rel_y);
  if (rn > get_reject_r()) {
    tracking_count_ = 0;
    return;
  }

  constexpr double kMaxPadZStep = 0.02;
  const double pad_z_target = kEmaAlphaPad * raw_pad_z + (1.0 - kEmaAlphaPad) * virtual_pad_z_;
  virtual_pad_z_ += std::clamp(pad_z_target - virtual_pad_z_, -kMaxPadZStep, kMaxPadZStep);

  target_enu_ = {abs_x, abs_y};
  target_rel_norm_ = rn;
  last_pose_time_ = now_sec();

  if (!align_yaw_to_tag_) {
    return;
  }

  const double target_lock_alt = (yaw_lock_stage_ <= 1) ? yaw_lock_alt_ : yaw_lock_alt_2_;
  if (state_ == PrecLandState::DESCEND_ABOVE_TARGET && !yaw_locked_ && get_alt() <= target_lock_alt) {
    yaw_lock_buf_.push_back(world_yaw_sample);
    if (static_cast<int>(yaw_lock_buf_.size()) >= yaw_lock_samples_) {
      tag_yaw_abs_ = compute_locked_yaw(yaw_lock_buf_);
      yaw_locked_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "[YAW-LOCK] latched target=%.1f deg from %zu samples at %.1fm",
        tag_yaw_abs_.value() * 180.0 / M_PI, yaw_lock_buf_.size(), get_alt());
    }
  }

  if (tracking_count_ % 15 == 0) {
    const double body_yaw = tf_ok ? get_yaw(q_att_) : get_yaw(h_q);
    RCLCPP_INFO(
      this->get_logger(),
      "[YAW-3D] alt=%.1fm stage=%d body=%.1f deg | sample=%.1f deg | locked=%s target=%.1f deg | buf=%zu/%d | sp=%.1f deg",
      pos_enu_.z(), yaw_lock_stage_, body_yaw * 180.0 / M_PI, world_yaw_sample * 180.0 / M_PI,
      yaw_locked_ ? "true" : "false", tag_yaw_abs_.has_value() ? tag_yaw_abs_.value() * 180.0 / M_PI : 0.0,
      yaw_lock_buf_.size(), yaw_lock_samples_, sp_yaw_ * 180.0 / M_PI);
  }
}

// ── MAVROS Service Helpers ────────────────────────────────

void ControlNode::pull_waypoints_immediately()
{
  if (!wp_pull_client_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<mavros_msgs::srv::WaypointPull::Request>();
  std::weak_ptr<ControlNode> weak_this = std::static_pointer_cast<ControlNode>(shared_from_this());
  wp_pull_client_->async_send_request(
    req, [weak_this](rclcpp::Client<mavros_msgs::srv::WaypointPull>::SharedFuture future) {
      auto node = weak_this.lock();
      if (!node) return;
      try {
        auto res = future.get();
        if (res->success) {
          RCLCPP_INFO(node->get_logger(), "Pulled waypoints: received=%u", res->wp_received);
        } else {
          RCLCPP_WARN(node->get_logger(), "Waypoint pull failed");
        }
      } catch (const std::exception & e) {
        RCLCPP_ERROR(node->get_logger(), "Waypoint pull error: %s", e.what());
      }
    });
}

void ControlNode::set_mode(const std::string & mode)
{
  if (!set_mode_client_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  req->custom_mode = mode;
  std::weak_ptr<ControlNode> weak_this = std::static_pointer_cast<ControlNode>(shared_from_this());
  set_mode_client_->async_send_request(
    req, [weak_this, mode](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
      auto node = weak_this.lock();
      if (!node) return;
      try {
        if (future.get()->mode_sent) {
          RCLCPP_INFO(node->get_logger(), "Set mode %s succeeded", mode.c_str());
        } else {
          RCLCPP_WARN(node->get_logger(), "Set mode %s failed (mode_sent=false)", mode.c_str());
          if (mode == "OFFBOARD") node->offboard_activated_ = false;
        }
      } catch (const std::exception & e) {
        RCLCPP_ERROR(node->get_logger(), "Set mode %s error: %s", mode.c_str(), e.what());
        if (mode == "OFFBOARD") node->offboard_activated_ = false;
      }
    });
}

void ControlNode::send_command(
  uint16_t command, float p1, float p2, float p3, float p4, float p5, float p6, float p7)
{
  if (!cmd_client_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
  req->command = command;
  req->param1 = p1;
  req->param2 = p2;
  req->param3 = p3;
  req->param4 = p4;
  req->param5 = p5;
  req->param6 = p6;
  req->param7 = p7;
  cmd_client_->async_send_request(req);
}

void ControlNode::disarm()
{
  RCLCPP_INFO(this->get_logger(), "Sending force-disarm (MAV_CMD 400, magic=21196)");
  std::weak_ptr<ControlNode> weak_this = std::static_pointer_cast<ControlNode>(shared_from_this());

  if (cmd_client_->service_is_ready()) {
    auto req = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
    req->command = 400;
    req->param1 = 0.0f;
    req->param2 = 21196.0f;
    cmd_client_->async_send_request(
      req, [weak_this](rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedFuture future) {
        auto node = weak_this.lock();
        if (!node) return;
        try {
          auto res = future.get();
          if (!res->success || res->result != 0) {
            RCLCPP_WARN(
              node->get_logger(), "Force-disarm rejected (success=%d result=%d) — will retry",
              res->success, res->result);
          } else {
            RCLCPP_INFO(node->get_logger(), "Force-disarm ACCEPTED by PX4");
          }
        } catch (const std::exception & e) {
          RCLCPP_ERROR(node->get_logger(), "Disarm command error: %s", e.what());
        }
      });
  } else {
    RCLCPP_ERROR(this->get_logger(), "cmd_client_ not ready — cannot send disarm");
  }

  if (arm_client_->service_is_ready()) {
    auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    req->value = false;
    arm_client_->async_send_request(
      req, [weak_this](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture f) {
        auto node = weak_this.lock();
        if (!node) return;
        try {
          if (!f.get()->success) {
            RCLCPP_WARN(node->get_logger(), "CommandBool disarm rejected");
          }
        } catch (const std::exception & e) {
          RCLCPP_WARN(node->get_logger(), "CommandBool disarm error: %s", e.what());
        }
      });
  }

  disarm_attempt_time_ = now_sec();
}

void ControlNode::set_px4_param_float(const std::string & param_id, float value)
{
  if (!param_set_client_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<mavros_msgs::srv::ParamSet::Request>();
  req->param_id = param_id;
  req->value.real = static_cast<double>(value);
  req->value.integer = 0;
  std::weak_ptr<ControlNode> weak_this = std::static_pointer_cast<ControlNode>(shared_from_this());
  param_set_client_->async_send_request(
    req, [weak_this, param_id, value](rclcpp::Client<mavros_msgs::srv::ParamSet>::SharedFuture f) {
      auto node = weak_this.lock();
      if (!node) return;
      try {
        if (f.get()->success) {
          RCLCPP_INFO(node->get_logger(), "Param %s set to %.2f", param_id.c_str(), value);
        } else {
          RCLCPP_WARN(node->get_logger(), "Param %s set failed", param_id.c_str());
        }
      } catch (const std::exception & e) {
        RCLCPP_WARN(node->get_logger(), "Param %s set error: %s", param_id.c_str(), e.what());
      }
    });
}

void ControlNode::query_px4_params()
{
  if (!param_get_client_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<mavros_msgs::srv::ParamGet::Request>();
  req->param_id = "RTL_PLD_MD";
  std::weak_ptr<ControlNode> weak_this = std::static_pointer_cast<ControlNode>(shared_from_this());
  param_get_client_->async_send_request(
    req, [weak_this](rclcpp::Client<mavros_msgs::srv::ParamGet>::SharedFuture f) {
      auto node = weak_this.lock();
      if (!node) return;
      try {
        auto res = f.get();
        if (res->success) {
          const int val = static_cast<int>(res->value.integer);
          if ((val == 0 || val == 1 || val == 2) && node->land_mode_ != val) {
            RCLCPP_INFO(node->get_logger(), "Synced PX4 RTL_PLD_MD: %d -> %d", node->land_mode_, val);
            node->land_mode_ = val;
          }
        }
      } catch (const std::exception & e) {
        RCLCPP_WARN(node->get_logger(), "Failed to query RTL_PLD_MD: %s", e.what());
      }
    });
}

void ControlNode::publish_static_transform(const std::string & camera_frame)
{
  if (tf_static_published_) {
    return;
  }
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->get_clock()->now();
  t.header.frame_id = "base_link";
  t.child_frame_id = camera_frame;
  t.transform.translation.x = camera_offset_x_;
  t.transform.translation.y = camera_offset_y_;
  t.transform.translation.z = camera_offset_z_;
  tf2::Quaternion q;
  q.setRPY(
    camera_mount_roll_ * M_PI / 180.0,
    camera_mount_pitch_ * M_PI / 180.0,
    camera_mount_yaw_ * M_PI / 180.0);
  t.transform.rotation = tf2::toMsg(q);
  tf_static_broadcaster_->sendTransform(t);
  tf_static_published_ = true;
  RCLCPP_INFO(
    this->get_logger(), "Published static TF base_link -> %s (RPY=%.1f, %.1f, %.1f)",
    camera_frame.c_str(), camera_mount_roll_, camera_mount_pitch_, camera_mount_yaw_);
}

// ── Math & Gates ──────────────────────────────────────────

std::pair<tf2::Vector3, tf2::Quaternion> ControlNode::get_historical_state(double time) const
{
  if (history_.empty()) {
    return {pos_enu_, q_att_};
  }
  auto it = std::lower_bound(
    history_.begin(), history_.end(), time,
    [](const auto & a, double val) { return std::get<0>(a) < val; });
  if (it == history_.end()) {
    return {std::get<1>(history_.back()), std::get<2>(history_.back())};
  }
  if (it == history_.begin()) {
    return {std::get<1>(history_.front()), std::get<2>(history_.front())};
  }
  auto prev_it = std::prev(it);
  auto chosen = (std::abs(std::get<0>(*it) - time) < std::abs(std::get<0>(*prev_it) - time))
    ? it : prev_it;
  return {std::get<1>(*chosen), std::get<2>(*chosen)};
}

double ControlNode::get_yaw(const tf2::Quaternion & q)
{
  double r = 0.0, p = 0.0, y = 0.0;
  tf2::Matrix3x3(q).getRPY(r, p, y);
  return y;
}

double ControlNode::wrap_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double ControlNode::circular_mean(const std::vector<double> & angles)
{
  double s = 0.0, c = 0.0;
  for (double a : angles) {
    s += std::sin(a);
    c += std::cos(a);
  }
  return std::atan2(s, c);
}

double ControlNode::compute_locked_yaw(const std::vector<double> & yaw_buf) const
{
  if (yaw_buf.empty()) {
    return sp_yaw_;
  }
  double avg = circular_mean(yaw_buf);
  if (tag_yaw_sign_ < 0.0) {
    avg = wrap_angle(avg + M_PI);
  }
  return wrap_angle(avg + tag_yaw_offset_);
}

void ControlNode::update_yaw()
{
  const double desired = (align_yaw_to_tag_ && tag_yaw_abs_.has_value())
    ? tag_yaw_abs_.value() : held_yaw_;
  const double step = yaw_slew_rate_ / ctrl_hz_;
  const double err = wrap_angle(desired - sp_yaw_);
  sp_yaw_ = (std::abs(err) <= step)
    ? desired
    : wrap_angle(sp_yaw_ + (err > 0.0 ? step : -step));
}

tf2::Vector3 ControlNode::camera_to_enu(
  double cam_x, double cam_y, const tf2::Quaternion & q_att) const
{
  if (camera_yaw_frame_ == "local") {
    return tf2::Vector3(cam_x, cam_y, 0.0);
  }
  const double yaw = get_yaw(q_att);
  const double xb = cam_y + camera_offset_x_;
  const double yb = -cam_x + camera_offset_y_;
  const double c = std::cos(yaw), s = std::sin(yaw);
  return tf2::Vector3(xb * c - yb * s, xb * s + yb * c, 0.0);
}

tf2::Vector3 ControlNode::calculate_visual_setpoint(double z_sp, double max_step) const
{
  const auto target_val = target_enu_filtered_.has_value() ? target_enu_filtered_ : target_enu_;
  if (!target_val.has_value()) {
    return tf2::Vector3(pos_enu_.x(), pos_enu_.y(), z_sp);
  }
  const double gain = get_servo_gain();
  double dx = gain * (target_val->first - pos_enu_.x());
  double dy = gain * (target_val->second - pos_enu_.y());
  const double d = std::hypot(dx, dy);
  if (d > max_step) {
    dx *= max_step / d;
    dy *= max_step / d;
  }
  return tf2::Vector3(pos_enu_.x() + dx, pos_enu_.y() + dy, z_sp);
}

double ControlNode::current_descent_rate() const
{
  const double z = get_alt();
  if (z > mpc_land_alt1_) return mpc_z_vel_max_dn_;
  if (z > mpc_land_alt2_) return mpc_land_speed_;
  if (z > mpc_land_alt_crawl_) {
    const double t = (z - mpc_land_alt_crawl_) / std::max(0.1, mpc_land_alt2_ - mpc_land_alt_crawl_);
    return mpc_land_crwl_ + (mpc_land_speed_ - mpc_land_crwl_) * t;
  }
  return mpc_land_crwl_;
}

tf2::Vector3 ControlNode::apply_slew_rate(const tf2::Vector3 & target_sp, double dt)
{
  if (dt <= 0.0) {
    return target_sp;
  }
  double vx = (target_sp.x() - sp_prev_.x()) / dt;
  double vy = (target_sp.y() - sp_prev_.y()) / dt;
  const double v_norm = std::hypot(vx, vy);
  if (v_norm > sp_vel_max_) {
    vx *= sp_vel_max_ / v_norm;
    vy *= sp_vel_max_ / v_norm;
  }

  double ax = (vx - sp_prev_vel_.x()) / dt;
  double ay = (vy - sp_prev_vel_.y()) / dt;
  const double a_norm = std::hypot(ax, ay);
  if (a_norm > sp_accel_max_) {
    ax *= sp_accel_max_ / a_norm;
    ay *= sp_accel_max_ / a_norm;
  }

  sp_prev_vel_.setValue(sp_prev_vel_.x() + ax * dt, sp_prev_vel_.y() + ay * dt, 0.0);
  sp_prev_.setValue(
    sp_prev_.x() + sp_prev_vel_.x() * dt,
    sp_prev_.y() + sp_prev_vel_.y() * dt,
    target_sp.z());
  return sp_prev_;
}

double ControlNode::get_alt() const { return std::max(0.0, pos_enu_.z() - virtual_pad_z_); }
double ControlNode::get_servo_gain() const
{
  const double span = std::max(0.1, high_alt_ - low_alt_);
  const double t = std::clamp((get_alt() - low_alt_) / span, 0.0, 1.0);
  return servo_gain_low_ * (1.0 - t) + servo_gain_high_ * t;
}
double ControlNode::get_align_r() const
{
  return std::clamp(align_r_bias_ + align_r_gain_ * get_alt(), align_r_min_, align_r_max_);
}
double ControlNode::get_descent_r() const
{
  return std::clamp(desc_r_bias_ + desc_r_gain_ * get_alt(), desc_r_min_, desc_r_max_);
}
double ControlNode::get_reject_r() const
{
  return std::clamp(reject_r_gain_ * get_alt(), reject_r_min_, reject_r_max_);
}
bool ControlNode::is_target_fresh()
{
  return last_pose_time_ > 0.0 && (now_sec() - last_pose_time_) < target_timeout_;
}
double ControlNode::now_sec() { return this->get_clock()->now().nanoseconds() * 1e-9; }

// ── FSM Core ──────────────────────────────────────────────

const char * ControlNode::state_name(PrecLandState s)
{
  switch (s) {
    case PrecLandState::IDLE: return "IDLE";
    case PrecLandState::START: return "START";
    case PrecLandState::HORIZONTAL_APPROACH: return "HORIZONTAL_APPROACH";
    case PrecLandState::DESCEND_ABOVE_TARGET: return "DESCEND_ABOVE_TARGET";
    case PrecLandState::FINAL_APPROACH: return "FINAL_APPROACH";
    case PrecLandState::SEARCH: return "SEARCH";
    case PrecLandState::TARGET_LOST: return "TARGET_LOST";
    case PrecLandState::FALLBACK: return "FALLBACK";
    case PrecLandState::DONE: return "DONE";
  }
  return "UNKNOWN";
}

bool ControlNode::can_transition(PrecLandState from, PrecLandState to)
{
  if (to == PrecLandState::IDLE || to == PrecLandState::DONE || to == PrecLandState::FALLBACK) {
    return true;
  }
  switch (from) {
    case PrecLandState::IDLE: return to == PrecLandState::START;
    case PrecLandState::START:
      return to == PrecLandState::HORIZONTAL_APPROACH || to == PrecLandState::SEARCH;
    case PrecLandState::HORIZONTAL_APPROACH:
      return to == PrecLandState::DESCEND_ABOVE_TARGET || to == PrecLandState::TARGET_LOST;
    case PrecLandState::DESCEND_ABOVE_TARGET:
      return to == PrecLandState::FINAL_APPROACH || to == PrecLandState::TARGET_LOST ||
             to == PrecLandState::SEARCH || to == PrecLandState::HORIZONTAL_APPROACH;
    case PrecLandState::FINAL_APPROACH: return false;
    case PrecLandState::SEARCH: return to == PrecLandState::HORIZONTAL_APPROACH;
    case PrecLandState::TARGET_LOST:
      return to == PrecLandState::HORIZONTAL_APPROACH || to == PrecLandState::DESCEND_ABOVE_TARGET ||
             to == PrecLandState::SEARCH || to == PrecLandState::FINAL_APPROACH;
    case PrecLandState::FALLBACK: return false;
    case PrecLandState::DONE: return to == PrecLandState::IDLE;
  }
  return false;
}

void ControlNode::transition(PrecLandState new_state)
{
  if (!can_transition(state_, new_state)) {
    RCLCPP_WARN(
      this->get_logger(), "FSM: rejected %s -> %s",
      state_name(state_), state_name(new_state));
    return;
  }

  RCLCPP_INFO(this->get_logger(), "FSM: %s -> %s", state_name(state_), state_name(new_state));
  state_ = new_state;

  if (new_state == PrecLandState::IDLE || new_state == PrecLandState::START) {
    yaw_locked_ = false;
    tag_yaw_abs_.reset();
    yaw_lock_buf_.clear();
    yaw_realign_complete_ = false;
    realign_cnt_ = 0;
    yaw_lock_stage_ = 0;
    target_enu_filtered_.reset();
  }
  if (new_state == PrecLandState::START) {
    sp_prev_ = pos_enu_;
    sp_prev_vel_.setZero();
    disarm_requested_ = false;
    auto_land_fallback_sent_ = false;
    virtual_pad_z_ = 0.0;
  }
  if (new_state == PrecLandState::FINAL_APPROACH) {
    const auto target_val = target_enu_filtered_.has_value() ? target_enu_filtered_ : target_enu_;
    final_x_ = target_val.has_value() ? target_val->first : pos_enu_.x();
    final_y_ = target_val.has_value() ? target_val->second : pos_enu_.y();
    final_approach_start_ = now_sec();
    final_approach_entry_z_ = pos_enu_.z();
    sp_prev_ = pos_enu_;
    sp_prev_vel_.setZero();
  }
}

void ControlNode::gimbal_tick()
{
  if (!cmd_client_->service_is_ready()) {
    return;
  }
  if (!gimbal_configured_) {
    send_command(1001, 1.0f, 191.0f);
    gimbal_configured_ = true;
  }
  const float pitch = (state_ != PrecLandState::IDLE && state_ != PrecLandState::DONE) ? -90.0f : 0.0f;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  send_command(1000, pitch, 0.0f, nan, nan, 0.0f);
  send_command(205, pitch, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 2.0f);
}

void ControlNode::control_loop()
{
  const double now = now_sec();
  const double wall_now =
    std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (last_loop_run_time_ > 0.0) {
    const double dt_loop = wall_now - last_loop_run_time_;
    if (dt_loop > 0.2) {
      RCLCPP_WARN(this->get_logger(), "Watchdog: control loop delayed %.3fs (wall)", dt_loop);
      if (state_ != PrecLandState::IDLE && state_ != PrecLandState::DONE && state_ != PrecLandState::FALLBACK) {
        RCLCPP_ERROR(this->get_logger(), "Watchdog triggered -> FALLBACK");
        transition(PrecLandState::FALLBACK);
        last_loop_run_time_ = wall_now;
        return;
      }
    }
  }
  last_loop_run_time_ = wall_now;

  if (state_ == PrecLandState::FINAL_APPROACH) {
    if (!armed_) {
      RCLCPP_INFO(this->get_logger(), "Drone disarmed. Landing complete.");
      disarm_requested_ = false;
      transition(PrecLandState::DONE);
      return;
    }
    if (disarm_requested_) {
      if ((now - disarm_attempt_time_) >= 0.2) {
        RCLCPP_WARN(
          this->get_logger(), "Retrying force-disarm (%.1fs elapsed)",
          now - disarm_attempt_time_first_);
        disarm();
      }
      if ((now - disarm_attempt_time_first_) > 2.0 && !auto_land_fallback_sent_) {
        RCLCPP_ERROR(this->get_logger(), "Force-disarm unconfirmed after 2s -> AUTO.LAND");
        set_mode("AUTO.LAND");
        auto_land_fallback_sent_ = true;
      }
    } else if (landed_state_ == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND) {
      RCLCPP_INFO(this->get_logger(), "ON_GROUND detected -> force-disarm");
      disarm_requested_ = true;
      disarm_attempt_time_first_ = now_sec();
      disarm();
    }
  }

  if (!is_target_fresh()) {
    tracking_count_ = 0;
  }

  switch (state_) {
    case PrecLandState::IDLE:                 st_idle(); break;
    case PrecLandState::START:                st_start(); break;
    case PrecLandState::HORIZONTAL_APPROACH:  st_horizontal_approach(); break;
    case PrecLandState::DESCEND_ABOVE_TARGET: st_descend_above_target(); break;
    case PrecLandState::FINAL_APPROACH:       st_final_approach(); break;
    case PrecLandState::SEARCH:               st_search(); break;
    case PrecLandState::TARGET_LOST:          st_target_lost(); break;
    case PrecLandState::FALLBACK:             st_fallback(); break;
    case PrecLandState::DONE:                 st_done(); break;
  }

  if (target_enu_.has_value() && is_target_fresh()) {
    if (!target_enu_filtered_.has_value()) {
      sp_prev_.setValue(target_enu_->first, target_enu_->second, 0.0);
      sp_prev_vel_.setZero();
      target_enu_filtered_ = target_enu_;
    } else {
      const auto filt = apply_slew_rate(
        tf2::Vector3(target_enu_->first, target_enu_->second, 0.0), 1.0 / ctrl_hz_);
      target_enu_filtered_ = {filt.x(), filt.y()};
    }
  } else {
    target_enu_filtered_.reset();
    sp_prev_ = pos_enu_;
    sp_prev_vel_.setZero();
  }

  update_yaw();

  if (state_ != PrecLandState::IDLE && state_ != PrecLandState::DONE &&
    state_ != PrecLandState::FALLBACK &&
    !(state_ == PrecLandState::FINAL_APPROACH && disarm_requested_))
  {
    geometry_msgs::msg::PoseStamped sp_msg;
    sp_msg.header.stamp = this->get_clock()->now();
    sp_msg.header.frame_id = "map";
    sp_msg.pose.position.x = sp_enu_.x();
    sp_msg.pose.position.y = sp_enu_.y();
    sp_msg.pose.position.z = sp_enu_.z();
    sp_msg.pose.orientation.z = std::sin(sp_yaw_ * 0.5);
    sp_msg.pose.orientation.w = std::cos(sp_yaw_ * 0.5);
    pub_sp_->publish(sp_msg);
  }

  std_msgs::msg::String state_msg;
  state_msg.data = state_name(state_);
  pub_state_->publish(state_msg);
}

// ── State Handlers ────────────────────────────────────────

void ControlNode::st_idle()
{
  if (!(is_landing_ && armed_)) {
    return;
  }

  int active_mode = land_mode_;
  for (size_t idx : {static_cast<size_t>(current_wp_seq_), static_cast<size_t>(current_wp_seq_ + 1)}) {
    if (idx < waypoints_.size() && (waypoints_[idx].command == 21 || waypoints_[idx].command == 85)) {
      active_mode = static_cast<int>(waypoints_[idx].param2);
      RCLCPP_INFO(
        this->get_logger(), "Mission landing: cmd=%d mode=%d (seq=%zu)",
        waypoints_[idx].command, active_mode, idx);
      break;
    }
  }
  if (active_mode == 0) {
    return;
  }

  land_mode_ = active_mode;
  RCLCPP_INFO(this->get_logger(), "AUTO.LAND detected -> taking over with OFFBOARD precision landing");
  land_hold_pos_ = pos_enu_;
  sp_enu_ = pos_enu_;
  held_yaw_ = get_yaw(q_att_);
  sp_yaw_ = held_yaw_;
  start_z_sp_ = pos_enu_.z();
  approach_alt_ = pos_enu_.z();
  search_cnt_ = 0;
  offboard_activated_ = false;
  target_enu_.reset();
  target_rel_norm_ = 9999.0;
  tracking_count_ = 0;
  transition(PrecLandState::START);
}

void ControlNode::st_start()
{
  const tf2::Vector3 hold = land_hold_pos_.has_value() ? land_hold_pos_.value() : pos_enu_;
  const double target_z = std::min(hold.z(), virtual_pad_z_ + search_alt_);
  start_z_sp_ = std::max(target_z, start_z_sp_ - current_descent_rate() / ctrl_hz_);
  sp_enu_.setValue(hold.x(), hold.y(), start_z_sp_);

  if (!offboard_activated_) {
    set_mode("OFFBOARD");
    offboard_activated_ = true;
    search_start_.reset();
    RCLCPP_INFO(this->get_logger(), "Requested OFFBOARD mode");
    return;
  }
  if (current_mode_ != "OFFBOARD") {
    if (target_counter_++ % ctrl_hz_ == 0) {
      set_mode("OFFBOARD");
    }
    return;
  }

  if (is_target_fresh() && tracking_count_ >= tracking_confirm_) {
    approach_alt_ = pos_enu_.z();
    align_start_ = now_sec();
    target_counter_ = 0;
    centered_count_ = 0;
    transition(PrecLandState::HORIZONTAL_APPROACH);
    return;
  }

  if (get_alt() <= search_alt_ + 0.3) {
    if (!search_start_.has_value()) {
      search_start_ = now_sec();
      RCLCPP_INFO(this->get_logger(), "At search alt (%.1fm), waiting 5s for target...", search_alt_);
    } else if ((now_sec() - search_start_.value()) > 5.0) {
      if (land_mode_ == 1) {
        RCLCPP_WARN(this->get_logger(), "Opportunistic mode: no target -> FALLBACK");
        transition(PrecLandState::FALLBACK);
      } else {
        RCLCPP_WARN(this->get_logger(), "Required mode: no target -> SEARCH");
        search_start_ = now_sec();
        transition(PrecLandState::SEARCH);
      }
    }
  } else {
    search_start_.reset();
  }
}

void ControlNode::st_horizontal_approach()
{
  if (!is_target_fresh()) {
    RCLCPP_WARN(this->get_logger(), "Target lost during approach");
    target_lost_start_ = now_sec();
    target_lost_from_ = PrecLandState::HORIZONTAL_APPROACH;
    transition(PrecLandState::TARGET_LOST);
    return;
  }

  sp_enu_ = calculate_visual_setpoint(approach_alt_, max_align_step_);
  const double ar = get_align_r();
  centered_count_ = (target_rel_norm_ <= ar) ? (centered_count_ + 1) : 0;

  if (target_counter_++ % ctrl_hz_ == 0) {
    RCLCPP_INFO(
      this->get_logger(), "APPROACH: alt=%.1f err=%.2f gate=%.2f cnt=%d/%d",
      get_alt(), target_rel_norm_, ar, centered_count_, align_confirm_);
  }

  if (centered_count_ >= align_confirm_) {
    descent_z_sp_ = pos_enu_.z();
    target_counter_ = 0;
    centered_count_ = 0;
    descent_drift_count_ = 0;
    transition(PrecLandState::DESCEND_ABOVE_TARGET);
    return;
  }

  if (align_start_.has_value() && (now_sec() - align_start_.value()) > align_timeout_) {
    if (target_rel_norm_ <= get_descent_r()) {
      descent_z_sp_ = pos_enu_.z();
      target_counter_ = 0;
      transition(PrecLandState::DESCEND_ABOVE_TARGET);
      return;
    }
    align_start_ = now_sec();
  }
}

void ControlNode::st_descend_above_target()
{
  if (!is_target_fresh()) {
    target_lost_start_ = now_sec();
    target_lost_from_ = PrecLandState::DESCEND_ABOVE_TARGET;
    transition(PrecLandState::TARGET_LOST);
    return;
  }

  const double dr = get_descent_r();
  const bool descent_ok = target_rel_norm_ <= dr;

  if (get_alt() < abort_alt_param_ && !descent_ok) {
    if ((now_sec() - last_pose_time_) <= 0.5 && target_rel_norm_ <= low_alt_max_err_) {
      RCLCPP_WARN(this->get_logger(), "Low-alt guarded commit -> FINAL_APPROACH");
      transition(PrecLandState::FINAL_APPROACH);
      return;
    }
  }

  if (align_yaw_to_tag_) {
    if (yaw_lock_stage_ == 0 && get_alt() <= yaw_lock_alt_) {
      yaw_lock_stage_ = 1;
      yaw_locked_ = false;
      yaw_lock_buf_.clear();
      yaw_realign_complete_ = false;
      realign_cnt_ = 0;
      yaw_lock_stage_start_ = now_sec();
      RCLCPP_INFO(this->get_logger(), "Entering Stage 1 Yaw Lock at %.1fm", yaw_lock_alt_);
    } else if (yaw_lock_stage_ == 1 && yaw_realign_complete_ && get_alt() <= yaw_lock_alt_2_) {
      yaw_lock_stage_ = 2;
      yaw_locked_ = false;
      yaw_lock_buf_.clear();
      yaw_realign_complete_ = false;
      realign_cnt_ = 0;
      yaw_lock_stage_start_ = now_sec();
      RCLCPP_INFO(this->get_logger(), "Entering Stage 2 Yaw Lock at %.1fm", yaw_lock_alt_2_);
    }
  }

  const bool in_lock_hover =
    align_yaw_to_tag_ && !yaw_realign_complete_ && (yaw_lock_stage_ == 1 || yaw_lock_stage_ == 2);
  const double yaw_err = std::abs(wrap_angle(sp_yaw_ - get_yaw(q_att_)));
  const bool rotating = align_yaw_to_tag_ && yaw_locked_ && yaw_err > (3.0 * M_PI / 180.0);

  if (in_lock_hover) {
    descent_z_sp_ = virtual_pad_z_ + ((yaw_lock_stage_ == 1) ? yaw_lock_alt_ : yaw_lock_alt_2_);
    descent_drift_count_ = 0;

    const double elapsed_hover = now_sec() - yaw_lock_stage_start_;
    if (elapsed_hover > yaw_lock_timeout_ && !yaw_locked_) {
      if (yaw_lock_buf_.size() >= static_cast<size_t>(yaw_lock_min_samples_)) {
        tag_yaw_abs_ = compute_locked_yaw(yaw_lock_buf_);
        yaw_locked_ = true;
        RCLCPP_WARN(
          this->get_logger(),
          "[YAW-TIMEOUT] Stage %d (%.1fs) using %zu samples: sp_yaw=%.1f deg",
          yaw_lock_stage_, elapsed_hover, yaw_lock_buf_.size(), tag_yaw_abs_.value() * 180.0 / M_PI);
      } else {
        yaw_realign_complete_ = true;
        RCLCPP_WARN(
          this->get_logger(),
          "[YAW-TIMEOUT] Stage %d (%.1fs) insufficient samples (%zu/%d) — skipping",
          yaw_lock_stage_, elapsed_hover, yaw_lock_buf_.size(), yaw_lock_min_samples_);
      }
    }

    if (!yaw_locked_) {
      if (target_counter_ % 15 == 0) {
        RCLCPP_INFO(
          this->get_logger(), "YAW-SAMPLING [Stage %d] %.1fm: %zu/%d",
          yaw_lock_stage_, get_alt(), yaw_lock_buf_.size(), yaw_lock_samples_);
      }
    } else if (rotating) {
      if (target_counter_ % 15 == 0) {
        RCLCPP_INFO(
          this->get_logger(), "YAW-ALIGN (ROTATING) [Stage %d]: err=%.1f deg",
          yaw_lock_stage_, yaw_err * 180.0 / M_PI);
      }
    } else {
      realign_cnt_ = descent_ok ? (realign_cnt_ + 1) : 0;
      if (realign_cnt_ >= 15) {
        yaw_realign_complete_ = true;
        RCLCPP_INFO(this->get_logger(), "YAW-ALIGN & RE-CENTERING COMPLETE [Stage %d]", yaw_lock_stage_);
      } else if (target_counter_ % 15 == 0) {
        RCLCPP_INFO(
          this->get_logger(), "YAW-ALIGN (RE-CENTERING) [Stage %d]: err=%.2fm gate=%.2fm cnt=%d/15",
          yaw_lock_stage_, target_rel_norm_, dr, realign_cnt_);
      }
    }
  } else if (descent_ok) {
    descent_drift_count_ = 0;
    descent_z_sp_ = std::max(virtual_pad_z_ + final_alt_param_, descent_z_sp_ - current_descent_rate() / ctrl_hz_);
  } else {
    ++descent_drift_count_;
    descent_z_sp_ = pos_enu_.z();
    if (target_counter_ % ctrl_hz_ == 0) {
      RCLCPP_WARN(this->get_logger(), "DESCENT Z-LOCK: err=%.2f > gate=%.2f", target_rel_norm_, dr);
    }
    if (descent_drift_count_ >= align_confirm_) {
      const bool physically_low = pos_enu_.z() < (final_alt_param_ + 0.5);
      if (get_alt() > abort_alt_param_ && !physically_low) {
        search_start_ = now_sec();
        transition(PrecLandState::SEARCH);
      } else {
        align_start_ = now_sec();
        centered_count_ = 0;
        transition(PrecLandState::HORIZONTAL_APPROACH);
      }
      return;
    }
  }

  if (rotating) {
    sp_enu_.setZ(descent_z_sp_);
  } else {
    sp_enu_ = calculate_visual_setpoint(descent_z_sp_, max_descent_step_);
  }

  if (target_counter_++ % ctrl_hz_ == 0) {
    RCLCPP_INFO(
      this->get_logger(), "DESCEND (%s): alt=%.2f z_sp=%.2f rate=%.2f err=%.2f gate=%.2f",
      descent_ok ? "descending" : "z-locked", get_alt(), descent_z_sp_,
      current_descent_rate(), target_rel_norm_, dr);
  }

  if (get_alt() <= final_alt_param_ + 0.15 ||
    landed_state_ == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND)
  {
    RCLCPP_INFO(
      this->get_logger(), "Final alt or ground contact (rel_alt=%.2fm landed=%u)",
      get_alt(), landed_state_);
    transition(PrecLandState::FINAL_APPROACH);
  }
}

void ControlNode::st_final_approach()
{
  const double elapsed = now_sec() - final_approach_start_;
  const double actual_drop = final_approach_entry_z_ - pos_enu_.z();
  const double expected_drop = final_descent_rate_ * elapsed;

  if (target_counter_++ % ctrl_hz_ == 0) {
    RCLCPP_INFO(
      this->get_logger(),
      "FINAL_APPROACH: t=%.1fs alt=%.3fm drop=%.3f/%.3fm final_xy=(%.2f,%.2f) landed=%u disarm_req=%s",
      elapsed, pos_enu_.z(), actual_drop, expected_drop, final_x_, final_y_,
      landed_state_, disarm_requested_ ? "true" : "false");
  }

  if (disarm_requested_) {
    sp_enu_.setZ(pos_enu_.z() - 0.2);
    return;
  }

  auto trigger_disarm = [&](const char * reason) {
    RCLCPP_INFO(this->get_logger(), "%s -> force-disarm", reason);
    set_px4_param_float("COM_DISARM_LAND", 0.1f);
    disarm_requested_ = true;
    disarm_attempt_time_first_ = now_sec();
    disarm();
  };

  if (landed_state_ == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND) {
    trigger_disarm("Ground contact via LandedState");
    return;
  }

  if (is_target_fresh()) {
    const auto target_val = target_enu_filtered_.has_value() ? target_enu_filtered_ : target_enu_;
    if (target_val.has_value()) {
      const double dx = target_val->first - final_x_;
      const double dy = target_val->second - final_y_;
      const double dist = std::hypot(dx, dy);
      if (dist > final_align_step_) {
        final_x_ += dx * (final_align_step_ / dist);
        final_y_ += dy * (final_align_step_ / dist);
      } else {
        final_x_ = target_val->first;
        final_y_ = target_val->second;
      }
    }
  }

  sp_enu_.setValue(final_x_, final_y_, final_approach_entry_z_ - expected_drop);

  if (elapsed >= 1.0 && (expected_drop - actual_drop) > 0.20) {
    trigger_disarm("Ground contact via altitude stall (>20cm)");
    return;
  }
  if (elapsed > final_approach_timeout_) {
    trigger_disarm("FINAL_APPROACH timeout");
  }
}

void ControlNode::st_search()
{
  const double s_alt = std::min(search_alt_, search_alt_max_);
  const auto target_val = target_enu_filtered_.has_value() ? target_enu_filtered_ : target_enu_;
  const tf2::Vector3 anchor = target_val.has_value()
    ? tf2::Vector3(target_val->first, target_val->second, 0.0)
    : (land_hold_pos_.has_value() ? land_hold_pos_.value() : pos_enu_);

  sp_enu_.setValue(anchor.x(), anchor.y(), virtual_pad_z_ + s_alt);

  if (is_target_fresh() && tracking_count_ >= tracking_confirm_) {
    approach_alt_ = pos_enu_.z();
    align_start_ = now_sec();
    target_counter_ = 0;
    centered_count_ = 0;
    transition(PrecLandState::HORIZONTAL_APPROACH);
    return;
  }

  if (search_start_.has_value() && (now_sec() - search_start_.value()) > search_timeout_) {
    ++search_cnt_;
    RCLCPP_WARN(this->get_logger(), "Search timeout (%d/%d)", search_cnt_, max_search_);
    if (search_cnt_ >= max_search_) {
      transition(PrecLandState::FALLBACK);
    } else {
      search_start_ = now_sec();
    }
  }
}

void ControlNode::st_target_lost()
{
  if (!target_lost_start_.has_value()) {
    target_lost_start_ = now_sec();
  }

  if (is_target_fresh() && tracking_count_ >= tracking_confirm_) {
    RCLCPP_INFO(this->get_logger(), "Target reacquired -> resuming %s", state_name(target_lost_from_));
    target_lost_start_.reset();
    target_counter_ = 0;
    centered_count_ = 0;
    if (target_lost_from_ == PrecLandState::HORIZONTAL_APPROACH) {
      align_start_ = now_sec();
    }
    transition(target_lost_from_);
    return;
  }

  sp_enu_ = pos_enu_;
  if ((now_sec() - target_lost_start_.value()) > target_loss_grace_) {
    const bool physically_low = pos_enu_.z() < (final_alt_param_ + 0.5);
    if (get_alt() > abort_alt_param_ && !physically_low) {
      search_start_ = now_sec();
      transition(PrecLandState::SEARCH);
    } else {
      RCLCPP_WARN(this->get_logger(), "Target lost near ground -> FINAL_APPROACH");
      transition(PrecLandState::FINAL_APPROACH);
    }
  }
}

void ControlNode::st_fallback()
{
  RCLCPP_WARN(this->get_logger(), "Fallback -> reverting to AUTO.LAND");
  set_mode("AUTO.LAND");
  transition(PrecLandState::DONE);
}

void ControlNode::st_done()
{
  if (!armed_) {
    RCLCPP_INFO(this->get_logger(), "LANDING COMPLETE — disarmed");
    transition(PrecLandState::IDLE);
  }
}

}  // namespace precision_landing

RCLCPP_COMPONENTS_REGISTER_NODE(precision_landing::ControlNode)
