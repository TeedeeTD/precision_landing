#include "precision_landing/control_node.hpp"

#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace precision_landing
{

namespace
{
// Core internal constants kept out of YAML to keep tuning surface minimal.
constexpr double kTargetTimeout = 5.0, kLossGrace = 1.5, kPoseClockMaxGap = 0.5;
constexpr double kAlignTimeout = 10.0, kSearchTimeout = 10.0, kFinalTimeout = 8.0;
constexpr double kAbortAlt = 0.3, kLowAltMaxErr = 0.10, kFinalStep = 0.05;
constexpr double kMaxAlignStep = 0.45, kMaxDescentStep = 0.35, kPadEma = 0.2, kPadStep = 0.02;
constexpr double kYawEma = 0.15, kYawFreezeAlt = 1.0, kStallThresh = 0.20, kWatchdogMax = 0.20, kZLeadSec = 0.75;
constexpr int kTrackConfirm = 10, kAlignConfirm = 10, kMaxSearch = 3;
}  // namespace

ControlNode::ControlNode(const rclcpp::NodeOptions & options)
: Node("control_node", options)
{
  target_topic_ = this->declare_parameter<std::string>("target_topic", "/landing/target_camera");
  cam_offset_.setValue(
    this->declare_parameter<double>("camera_offset_x", 0.157),
    this->declare_parameter<double>("camera_offset_y", 0.0),
    this->declare_parameter<double>("camera_offset_z", -0.15));
  q_cam_body_.setRPY(
    this->declare_parameter<double>("camera_mount_roll", 180.0) * M_PI / 180.0,
    this->declare_parameter<double>("camera_mount_pitch", 0.0) * M_PI / 180.0,
    this->declare_parameter<double>("camera_mount_yaw", -90.0) * M_PI / 180.0);
  q_cam_body_.normalize();

  ctrl_hz_ = std::max(1, static_cast<int>(this->declare_parameter<int>("ctrl_hz", 30)));
  land_mode_ = this->declare_parameter<int>("land_mode", 2);
  align_yaw_ = this->declare_parameter<bool>("align_yaw_to_tag", true);
  yaw_slew_ = this->declare_parameter<double>("yaw_slew_rate", 0.6);
  search_alt_ = this->declare_parameter<double>("search_alt", 10.0);
  final_alt_ = this->declare_parameter<double>("final_alt", 0.2);
  vel_max_ = this->declare_parameter<double>("sp_vel_max", 1.1);
  accel_max_ = this->declare_parameter<double>("sp_accel_max", 1.5);
  servo_gain_low_ = this->declare_parameter<double>("servo_gain_low", 0.22);
  servo_gain_high_ = this->declare_parameter<double>("servo_gain_high", 0.35);
  final_descent_rate_ = this->declare_parameter<double>("final_descent_rate", 0.20);
  align_r_min_ = this->declare_parameter<double>("align_r_min", 0.12);
  align_r_max_ = this->declare_parameter<double>("align_r_max", 1.2);
  align_r_gain_ = this->declare_parameter<double>("align_r_gain", 0.09);
  align_r_bias_ = this->declare_parameter<double>("align_r_bias", 0.08);
  desc_r_min_ = this->declare_parameter<double>("desc_r_min", 0.15);
  desc_r_max_ = this->declare_parameter<double>("desc_r_max", 1.5);
  desc_r_gain_ = this->declare_parameter<double>("desc_r_gain", 0.12);
  desc_r_bias_ = this->declare_parameter<double>("desc_r_bias", 0.10);
  hacc_rad_ = this->declare_parameter<double>("hacc_rad", 0.20);

  const auto pose_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

  pub_sp_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/setpoint_position/local", 10);
  pub_state_ = this->create_publisher<std_msgs::msg::String>("/lander/state", 10);
  sub_pos_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/mavros/local_position/pose", pose_qos, std::bind(&ControlNode::onPos, this, std::placeholders::_1));
  sub_target_ = this->create_subscription<dib_msgs::msg::LandingTarget6D>(
    target_topic_, 10, std::bind(&ControlNode::onTarget, this, std::placeholders::_1));
  sub_state_ = this->create_subscription<mavros_msgs::msg::State>(
    "/mavros/state", state_qos, std::bind(&ControlNode::onState, this, std::placeholders::_1));
  sub_ext_ = this->create_subscription<mavros_msgs::msg::ExtendedState>(
    "/mavros/extended_state", state_qos, std::bind(&ControlNode::onExtState, this, std::placeholders::_1));
  sub_wp_ = this->create_subscription<mavros_msgs::msg::WaypointList>(
    "/mavros/mission/waypoints", state_qos,
    [this](const mavros_msgs::msg::WaypointList::SharedPtr m) { waypoints_ = m->waypoints; wp_seq_ = m->current_seq; });

  cli_mode_ = this->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
  cli_arm_ = this->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
  cli_cmd_ = this->create_client<mavros_msgs::srv::CommandLong>("/mavros/cmd/command");
  cli_pget_ = this->create_client<rcl_interfaces::srv::GetParameters>("/mavros/param/get_parameters");
  cli_pset_ = this->create_client<rcl_interfaces::srv::SetParameters>("/mavros/param/set_parameters");
  cli_wp_ = this->create_client<mavros_msgs::srv::WaypointPull>("/mavros/mission/pull");

  loop_timer_ = this->create_wall_timer(
    std::chrono::duration<double>(1.0 / ctrl_hz_), std::bind(&ControlNode::controlLoop, this));
  gimbal_timer_ = this->create_wall_timer(std::chrono::seconds(2), std::bind(&ControlNode::gimbalTick, this));
  RCLCPP_INFO(this->get_logger(), "ControlNode ready: topic=%s hz=%d mode=%d", target_topic_.c_str(), ctrl_hz_, land_mode_);
}

void ControlNode::onPos(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  pos_.setValue(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
  tf2::fromMsg(msg->pose.orientation, q_att_);
  history_.emplace_back(msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9, pos_, q_att_);
  if (history_.size() > 150) history_.pop_front();
}

void ControlNode::onState(const mavros_msgs::msg::State::SharedPtr msg)
{
  mode_ = msg->mode;
  armed_ = msg->armed;
  if (msg->connected && !connected_) {
    pullWaypoints();
    syncPx4DescentParams();
  }
  connected_ = msg->connected;
  const bool landing = (msg->mode == "AUTO.LAND") ||
    (landed_state_ == mavros_msgs::msg::ExtendedState::LANDED_STATE_LANDING);
  if (landing && !is_landing_) pullWaypoints();
  is_landing_ = landing;
}

void ControlNode::onExtState(const mavros_msgs::msg::ExtendedState::SharedPtr msg)
{
  landed_state_ = msg->landed_state;
  if (!is_landing_ && msg->landed_state == mavros_msgs::msg::ExtendedState::LANDED_STATE_LANDING) {
    is_landing_ = true;
    pullWaypoints();
  }
}

std::pair<tf2::Vector3, tf2::Quaternion> ControlNode::lookupPose(double t_cam) const
{
  // Fall back to latest pose if clocks differ or image stamp is stale (> 0.5s).
  if (history_.empty() || std::abs(t_cam - std::get<0>(history_.back())) > kPoseClockMaxGap) {
    return {pos_, q_att_};
  }
  auto it = std::lower_bound(history_.begin(), history_.end(), t_cam,
    [](const auto & a, double t) { return std::get<0>(a) < t; });
  if (it == history_.end()) return {std::get<1>(history_.back()), std::get<2>(history_.back())};
  if (it == history_.begin()) return {std::get<1>(history_.front()), std::get<2>(history_.front())};
  auto prev = std::prev(it);
  auto chosen = (std::abs(std::get<0>(*it) - t_cam) < std::abs(std::get<0>(*prev) - t_cam)) ? it : prev;
  return {std::get<1>(*chosen), std::get<2>(*chosen)};
}

void ControlNode::onTarget(const dib_msgs::msg::LandingTarget6D::SharedPtr msg)
{
  if (msg->tag_id < 0 || !std::isfinite(msg->x) || !std::isfinite(msg->y) || !std::isfinite(msg->z) ||
    !std::isfinite(msg->roll) || !std::isfinite(msg->pitch) || !std::isfinite(msg->yaw))
  {
    return;
  }

  // Single direct quaternion transform: map <- base_link <- camera_optical_frame <- tag.
  const double t_cam = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
  const auto [h_pos, h_q] = lookupPose(t_cam);
  const tf2::Vector3 p_enu = h_pos + tf2::quatRotate(h_q, cam_offset_ + tf2::quatRotate(q_cam_body_, tf2::Vector3(msg->x, msg->y, msg->z)));
  const double rn = std::hypot(p_enu.x() - pos_.x(), p_enu.y() - pos_.y());
  if (rn > std::clamp(0.50 * alt(), 1.0, 5.0)) {
    track_cnt_ = 0;
    return;
  }

  ++track_cnt_;
  // Reject glitched marker depth spikes so virtual_pad_z_ cannot drift toward drone altitude.
  if (std::abs(p_enu.z() - virtual_pad_z_) <= 1.5) {
    const double pad_tgt = kPadEma * p_enu.z() + (1.0 - kPadEma) * virtual_pad_z_;
    virtual_pad_z_ += std::clamp(pad_tgt - virtual_pad_z_, -kPadStep, kPadStep);
  }
  target_ = {p_enu.x(), p_enu.y()};
  rel_err_ = rn;
  last_target_t_ = nowSec();

  if (align_yaw_ && state_ == State::DESCEND_ABOVE_TARGET && alt() > kYawFreezeAlt) {
    tf2::Quaternion q_tag;
    q_tag.setRPY(msg->roll, msg->pitch, msg->yaw);
    q_tag.normalize();
    const double sample = getYaw(h_q * q_cam_body_ * q_tag);
    tag_yaw_ = tag_yaw_.has_value() ? wrap(*tag_yaw_ + kYawEma * wrap(sample - *tag_yaw_)) : sample;
  }
}

void ControlNode::setMode(const std::string & mode)
{
  auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  req->custom_mode = mode;
  call_service<mavros_msgs::srv::SetMode>(cli_mode_, req, "set_mode",
    [mode](ControlNode & n, const auto & res) {
      if (!res->mode_sent && mode == "OFFBOARD") n.offboard_req_ = false;
      RCLCPP_INFO(n.get_logger(), "set_mode %s -> %s", mode.c_str(), res->mode_sent ? "OK" : "FAIL");
    });
}

void ControlNode::sendCmd(uint16_t cmd, float p1, float p2, float p3, float p4, float p7)
{
  if (!cli_cmd_->service_is_ready()) return;
  auto req = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
  req->command = cmd;
  req->param1 = p1; req->param2 = p2; req->param3 = p3; req->param4 = p4; req->param7 = p7;
  cli_cmd_->async_send_request(req);
}

void ControlNode::pullWaypoints()
{
  call_service<mavros_msgs::srv::WaypointPull>(
    cli_wp_, std::make_shared<mavros_msgs::srv::WaypointPull::Request>(), "wp_pull",
    [](ControlNode & n, const auto & res) {
      RCLCPP_INFO(n.get_logger(), "wp_pull ok=%d count=%u", res->success, res->wp_received);
    });
}

void ControlNode::syncPx4DescentParams()
{
  if (px4_sync_mask_ == 0x3F || !cli_pget_->service_is_ready()) return;
  auto req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  req->names = {
    "MPC_LAND_ALT1", "MPC_LAND_ALT2", "MPC_LAND_ALT3",
    "MPC_LAND_CRWL", "MPC_LAND_SPEED", "MPC_Z_VEL_MAX_DN",
  };
  call_service<rcl_interfaces::srv::GetParameters>(cli_pget_, req, "get_parameters",
    [](ControlNode & n, const auto & res) {
      double ControlNode::* fields[] = {
        &ControlNode::mpc_land_alt1_, &ControlNode::mpc_land_alt2_, &ControlNode::mpc_land_alt3_,
        &ControlNode::mpc_land_crwl_, &ControlNode::mpc_land_speed_, &ControlNode::mpc_z_vel_max_dn_,
      };
      const size_t count = std::min(res->values.size(), size_t(6));
      for (size_t i = 0; i < count; ++i) {
        const auto & v = res->values[i];
        double val = std::numeric_limits<double>::quiet_NaN();
        if (v.type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE) val = v.double_value;
        else if (v.type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) val = static_cast<double>(v.integer_value);
        else continue;
        // Altitudes may be 0.0; speeds must be strictly positive.
        const bool ok = (i < 3) ? (std::isfinite(val) && val >= 0.0) : (std::isfinite(val) && val > 0.0);
        if (ok) {
          n.*(fields[i]) = val;
          n.px4_sync_mask_ |= static_cast<uint8_t>(1u << i);
        }
      }
      if (n.px4_sync_mask_ == 0x3F) {
        RCLCPP_INFO(n.get_logger(),
          "Synced PX4 descent params (6/6): ALT1=%.2f ALT2=%.2f ALT3=%.2f CRWL=%.2f SPEED=%.2f MAX_DN=%.2f",
          n.mpc_land_alt1_, n.mpc_land_alt2_, n.mpc_land_alt3_,
          n.mpc_land_crwl_, n.mpc_land_speed_, n.mpc_z_vel_max_dn_);
      }
    });
}

void ControlNode::requestDisarm(const char * reason)
{
  RCLCPP_INFO(this->get_logger(), "%s -> force-disarm", reason);
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  rcl_interfaces::msg::Parameter p;
  p.name = "COM_DISARM_LAND";
  p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  p.value.double_value = 0.1;
  req->parameters.push_back(p);
  call_service<rcl_interfaces::srv::SetParameters>(cli_pset_, req, "set_parameters", [](ControlNode &, const auto &) {});
  disarm_req_ = true;
  disarm_first_t_ = nowSec();
  sendDisarm();
}

void ControlNode::sendDisarm()
{
  auto cmd = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
  cmd->command = 400; cmd->param2 = 21196.0f;
  call_service<mavros_msgs::srv::CommandLong>(cli_cmd_, cmd, "force_disarm",
    [](ControlNode & n, const auto & res) {
      if (!res->success || res->result != 0)
        RCLCPP_WARN(n.get_logger(), "force-disarm rejected (ok=%d res=%d)", res->success, res->result);
    });
  auto arm = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
  arm->value = false;
  call_service<mavros_msgs::srv::CommandBool>(cli_arm_, arm, "arm_disarm", [](ControlNode &, const auto &) {});
  disarm_last_t_ = nowSec();
}

void ControlNode::gimbalTick()
{
  if (px4_sync_mask_ != 0x3F) syncPx4DescentParams();
  if (!cli_cmd_->service_is_ready()) return;
  if (!gimbal_ready_) { sendCmd(1001, 1.0f, 191.0f); gimbal_ready_ = true; }
  const float pitch = (state_ != State::IDLE) ? -90.0f : 0.0f;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  sendCmd(1000, pitch, 0.0f, nan, nan, 0.0f);
  sendCmd(205, pitch, 0.0f, 0.0f, 0.0f, 2.0f);
}

void ControlNode::transition(State next)
{
  RCLCPP_INFO(this->get_logger(), "FSM: %s -> %s", stateName(state_), stateName(next));
  state_ = next;
  log_cnt_ = 0;
  if (next == State::IDLE) {
    tag_yaw_.reset(); target_filt_.reset();
    disarm_req_ = auto_land_esc_ = fallback_sent_ = offboard_req_ = false;
  } else if (next == State::APPROACH) {
    align_cnt_ = drift_cnt_ = 0;
    align_t0_.reset(); wait_t0_.reset();
    sp_prev_ = pos_; sp_vel_.setZero();
  } else if (next == State::DESCEND_ABOVE_TARGET) {
    descent_z_sp_ = pos_.z(); drift_cnt_ = 0;
  } else if (next == State::FINAL_APPROACH) {
    const auto tgt = target_filt_.has_value() ? target_filt_ : target_;
    final_x_ = tgt ? tgt->first : pos_.x();
    final_y_ = tgt ? tgt->second : pos_.y();
    final_entry_z_ = pos_.z();
    final_t0_ = nowSec();
  } else if (next == State::SEARCH) {
    hold_pos_ = pos_;
    search_t0_ = nowSec();
  }
}

void ControlNode::controlLoop()
{
  const double now = nowSec();
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (last_wall_t_ > 0.0 && (wall - last_wall_t_) > kWatchdogMax && state_ != State::IDLE && state_ != State::FALLBACK) {
    RCLCPP_ERROR(this->get_logger(), "Watchdog delayed %.3fs -> FALLBACK", wall - last_wall_t_);
    transition(State::FALLBACK);
  }
  last_wall_t_ = wall;

  if (!targetFresh()) track_cnt_ = 0;

  if (target_ && targetFresh()) {
    if (!target_filt_) {
      sp_prev_.setValue(target_->first, target_->second, 0.0);
      sp_vel_.setZero();
      target_filt_ = target_;
    } else {
      updateSlew(tf2::Vector3(target_->first, target_->second, 0.0), 1.0 / ctrl_hz_);
      target_filt_ = {sp_prev_.x(), sp_prev_.y()};
    }
  } else {
    target_filt_.reset();
    sp_prev_ = pos_;
    sp_vel_.setZero();
  }

  switch (state_) {
    case State::IDLE:
      if (is_landing_ && armed_) {
        int m = land_mode_;
        for (size_t i : {size_t(wp_seq_), size_t(wp_seq_ + 1)}) {
          if (i < waypoints_.size() && (waypoints_[i].command == 21 || waypoints_[i].command == 85)) {
            m = static_cast<int>(waypoints_[i].param2); break;
          }
        }
        if (m == 0) break;
        land_mode_ = m;
        hold_pos_ = sp_ = pos_;
        held_yaw_ = sp_yaw_ = getYaw(q_att_);
        start_z_sp_ = approach_alt_ = pos_.z();
        virtual_pad_z_ = 0.0; search_cnt_ = track_cnt_ = 0;
        target_.reset(); target_filt_.reset(); rel_err_ = 9999.0;
        tag_yaw_.reset(); offboard_req_ = disarm_req_ = auto_land_esc_ = fallback_sent_ = false;
        transition(State::APPROACH);
      }
      break;

    case State::APPROACH: {
      if (!offboard_req_) { setMode("OFFBOARD"); offboard_req_ = true; }
      else if (mode_ != "OFFBOARD" && log_cnt_++ % ctrl_hz_ == 0) setMode("OFFBOARD");

      if (mode_ == "OFFBOARD" && targetFresh() && track_cnt_ >= kTrackConfirm) {
        if (!align_t0_) { approach_alt_ = pos_.z(); align_t0_ = now; }
        sp_ = servoSetpoint(approach_alt_, kMaxAlignStep);
        align_cnt_ = (rel_err_ <= alignR()) ? (align_cnt_ + 1) : 0;
        if (align_cnt_ >= kAlignConfirm || (now - *align_t0_ > kAlignTimeout && rel_err_ <= descR())) {
          transition(State::DESCEND_ABOVE_TARGET);
        } else if (now - *align_t0_ > kAlignTimeout) {
          align_t0_ = now;
        }
        break;
      }

      const tf2::Vector3 hold = hold_pos_.value_or(pos_);
      start_z_sp_ = std::max(std::min(hold.z(), virtual_pad_z_ + search_alt_), start_z_sp_ - descentRate() / ctrl_hz_);
      sp_.setValue(hold.x(), hold.y(), start_z_sp_);
      if (alt() <= search_alt_ + 0.3) {
        if (!wait_t0_) wait_t0_ = now;
        else if (now - *wait_t0_ > 5.0) {
          RCLCPP_WARN(this->get_logger(), "APPROACH wait timeout: mode=%s track=%d age=%.2f alt=%.2f pad_z=%.2f",
            mode_.c_str(), track_cnt_, last_target_t_ > 0 ? now - last_target_t_ : -1.0, alt(), virtual_pad_z_);
          transition(land_mode_ == 1 ? State::FALLBACK : State::SEARCH);
        }
      } else {
        wait_t0_.reset();
      }
      break;
    }

    case State::DESCEND_ABOVE_TARGET: {
      if (!targetFresh()) {
        if ((alt() <= final_alt_ + 0.15 || alt() <= kAbortAlt) && rel_err_ <= descR()) {
          RCLCPP_INFO(this->get_logger(), "DESCEND target stale near ground & pad: age=%.2f alt=%.2f err=%.2f gate=%.2f -> FINAL_APPROACH",
            now - last_target_t_, alt(), rel_err_, descR());
          transition(State::FINAL_APPROACH); break;
        }
        RCLCPP_WARN(this->get_logger(), "DESCEND target stale: age=%.2f alt=%.2f", now - last_target_t_, alt());
        transition(State::SEARCH); break;
      }
      const double dr = descR();
      const bool ok = rel_err_ <= dr;
      if (alt() < kAbortAlt && !ok && (now - last_target_t_) <= 0.5 && rel_err_ <= kLowAltMaxErr) {
        transition(State::FINAL_APPROACH); break;
      }
      if (ok) {
        drift_cnt_ = 0;
        const double v_des = descentRate();
        const double z_floor = std::max(virtual_pad_z_ + final_alt_, pos_.z() - v_des * kZLeadSec);
        descent_z_sp_ = std::max(z_floor, descent_z_sp_ - v_des / ctrl_hz_);
      } else {
        descent_z_sp_ = pos_.z();
        if (++drift_cnt_ >= kAlignConfirm) {
          RCLCPP_WARN(this->get_logger(), "DESCEND drift: err=%.2f gate=%.2f alt=%.2f pad_z=%.2f",
            rel_err_, dr, alt(), virtual_pad_z_);
          transition((alt() > kAbortAlt && pos_.z() >= final_alt_ + 0.5) ? State::SEARCH : State::APPROACH);
          break;
        }
      }
      sp_ = servoSetpoint(descent_z_sp_, kMaxDescentStep);
      if (log_cnt_++ % ctrl_hz_ == 0) {
        RCLCPP_INFO(this->get_logger(), "DESCEND: alt=%.2f z_sp=%.2f err=%.2f gate=%.2f", alt(), descent_z_sp_, rel_err_, dr);
      }
      if (alt() <= final_alt_ + 0.15 || landed_state_ == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND) {
        transition(State::FINAL_APPROACH);
      }
      break;
    }

    case State::FINAL_APPROACH: {
      if (!armed_) { RCLCPP_INFO(this->get_logger(), "Disarmed. Landing complete."); transition(State::IDLE); return; }
      if (disarm_req_) {
        if (now - disarm_last_t_ >= 0.2) sendDisarm();
        if (now - disarm_first_t_ > 2.0 && !auto_land_esc_) {
          RCLCPP_ERROR(this->get_logger(), "Disarm unconfirmed after 2s -> AUTO.LAND");
          setMode("AUTO.LAND"); auto_land_esc_ = true;
        }
        break;
      }
      const double elapsed = now - final_t0_;
      const double exp_drop = final_descent_rate_ * elapsed;
      const double act_drop = final_entry_z_ - pos_.z();
      if (landed_state_ == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND) {
        requestDisarm("ON_GROUND"); break;
      }
      if (targetFresh()) {
        if (const auto tgt = target_filt_.has_value() ? target_filt_ : target_) {
          const double dx = tgt->first - final_x_, dy = tgt->second - final_y_, d = std::hypot(dx, dy);
          const double k = (d > kFinalStep) ? (kFinalStep / d) : 1.0;
          final_x_ += dx * k; final_y_ += dy * k;
        }
      }
      sp_.setValue(final_x_, final_y_, final_entry_z_ - exp_drop);
      if (elapsed >= 1.0 && (exp_drop - act_drop) > kStallThresh) requestDisarm("Altitude stall (>20cm)");
      else if (elapsed > kFinalTimeout) requestDisarm("FINAL_APPROACH timeout");
      break;
    }

    case State::SEARCH: {
      const double elapsed = search_t0_ ? (now - *search_t0_) : 0.0;
      if (targetFresh() && track_cnt_ >= kTrackConfirm) { transition(State::APPROACH); break; }
      if (elapsed <= kLossGrace) {
        sp_ = hold_pos_.value_or(pos_);
      } else if (alt() <= kAbortAlt || pos_.z() < final_alt_ + 0.5) {
        transition(State::FINAL_APPROACH); break;
      } else {
        const auto tgt = target_filt_.has_value() ? target_filt_ : target_;
        const tf2::Vector3 anchor = tgt ? tf2::Vector3(tgt->first, tgt->second, 0.0) : hold_pos_.value_or(pos_);
        sp_.setValue(anchor.x(), anchor.y(), virtual_pad_z_ + search_alt_);
      }
      if (elapsed > kSearchTimeout) {
        ++search_cnt_;
        RCLCPP_WARN(this->get_logger(), "Search timeout (%d/%d)", search_cnt_, kMaxSearch);
        if (search_cnt_ >= kMaxSearch) transition(State::FALLBACK);
        else search_t0_ = now;
      }
      break;
    }

    case State::FALLBACK:
      if (!fallback_sent_) { setMode("AUTO.LAND"); fallback_sent_ = true; }
      if (!armed_) transition(State::IDLE);
      break;
  }

  const double yaw_des = (align_yaw_ && tag_yaw_.has_value()) ? *tag_yaw_ : held_yaw_;
  const double yaw_err = wrap(yaw_des - sp_yaw_), yaw_step = yaw_slew_ / ctrl_hz_;
  sp_yaw_ = (std::abs(yaw_err) <= yaw_step) ? yaw_des : wrap(sp_yaw_ + (yaw_err > 0.0 ? yaw_step : -yaw_step));

  if (state_ != State::IDLE && state_ != State::FALLBACK && !(state_ == State::FINAL_APPROACH && disarm_req_)) {
    geometry_msgs::msg::PoseStamped sp;
    sp.header.stamp = this->get_clock()->now();
    sp.header.frame_id = "map";
    sp.pose.position.x = sp_.x(); sp.pose.position.y = sp_.y(); sp.pose.position.z = sp_.z();
    sp.pose.orientation.z = std::sin(sp_yaw_ * 0.5);
    sp.pose.orientation.w = std::cos(sp_yaw_ * 0.5);
    pub_sp_->publish(sp);
  }
  std_msgs::msg::String st;
  st.data = stateName(state_);
  pub_state_->publish(st);
}

tf2::Vector3 ControlNode::servoSetpoint(double z_sp, double max_step) const
{
  const auto tgt = target_filt_.has_value() ? target_filt_ : target_;
  if (!tgt) return tf2::Vector3(pos_.x(), pos_.y(), z_sp);
  const double t = std::clamp((alt() - 5.0) / 3.0, 0.0, 1.0);
  const double gain = servo_gain_low_ * (1.0 - t) + servo_gain_high_ * t;
  double dx = gain * (tgt->first - pos_.x()), dy = gain * (tgt->second - pos_.y());
  if (const double d = std::hypot(dx, dy); d > max_step) { dx *= max_step / d; dy *= max_step / d; }
  return tf2::Vector3(pos_.x() + dx, pos_.y() + dy, z_sp);
}

void ControlNode::updateSlew(const tf2::Vector3 & target, double dt)
{
  if (dt <= 0.0) return;
  double vx = (target.x() - sp_prev_.x()) / dt, vy = (target.y() - sp_prev_.y()) / dt;
  if (const double v = std::hypot(vx, vy); v > vel_max_) { vx *= vel_max_ / v; vy *= vel_max_ / v; }
  double ax = (vx - sp_vel_.x()) / dt, ay = (vy - sp_vel_.y()) / dt;
  if (const double a = std::hypot(ax, ay); a > accel_max_) { ax *= accel_max_ / a; ay *= accel_max_ / a; }
  sp_vel_.setValue(sp_vel_.x() + ax * dt, sp_vel_.y() + ay * dt, 0.0);
  sp_prev_.setValue(sp_prev_.x() + sp_vel_.x() * dt, sp_prev_.y() + sp_vel_.y() * dt, 0.0);
}

double ControlNode::alt() const { return std::max(0.0, pos_.z() - virtual_pad_z_); }
double ControlNode::descentRate() const
{
  const double z = alt();
  if (z >= mpc_land_alt1_) return mpc_z_vel_max_dn_;
  if (z >= mpc_land_alt2_) {
    const double t = (z - mpc_land_alt2_) / std::max(0.1, mpc_land_alt1_ - mpc_land_alt2_);
    return mpc_land_speed_ + (mpc_z_vel_max_dn_ - mpc_land_speed_) * t;
  }
  if (z >= mpc_land_alt3_) {
    const double t = (z - mpc_land_alt3_) / std::max(0.1, mpc_land_alt2_ - mpc_land_alt3_);
    return mpc_land_crwl_ + (mpc_land_speed_ - mpc_land_crwl_) * t;
  }
  return mpc_land_crwl_;
}
double ControlNode::alignR() const { return std::clamp(align_r_bias_ + align_r_gain_ * alt(), align_r_min_, align_r_max_); }
double ControlNode::descR() const { return std::clamp(desc_r_bias_ + desc_r_gain_ * alt(), desc_r_min_, desc_r_max_); }
bool ControlNode::targetFresh() { return last_target_t_ > 0.0 && (nowSec() - last_target_t_) < kTargetTimeout; }
double ControlNode::nowSec() { return this->get_clock()->now().nanoseconds() * 1e-9; }
double ControlNode::getYaw(const tf2::Quaternion & q) { double r, p, y; tf2::Matrix3x3(q).getRPY(r, p, y); return y; }
double ControlNode::wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
const char * ControlNode::stateName(State s)
{
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::APPROACH: return "APPROACH";
    case State::DESCEND_ABOVE_TARGET: return "DESCEND_ABOVE_TARGET";
    case State::FINAL_APPROACH: return "FINAL_APPROACH";
    case State::SEARCH: return "SEARCH";
    case State::FALLBACK: return "FALLBACK";
  }
  return "UNKNOWN";
}

}  // namespace precision_landing

RCLCPP_COMPONENTS_REGISTER_NODE(precision_landing::ControlNode)
