#ifndef PRECISION_LANDING__CONTROL_NODE_HPP_
#define PRECISION_LANDING__CONTROL_NODE_HPP_

#include <dib_msgs/msg/landing_target6_d.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/waypoint_list.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/command_long.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <mavros_msgs/srv/waypoint_pull.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include <deque>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace precision_landing
{

enum class State { IDLE, APPROACH, DESCEND_ABOVE_TARGET, FINAL_APPROACH, SEARCH, FALLBACK };

class ControlNode : public rclcpp::Node
{
public:
  explicit ControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  template<typename Srv, typename OnResp>
  bool call_service(
    const typename rclcpp::Client<Srv>::SharedPtr & cli,
    const typename Srv::Request::SharedPtr & req,
    const char * tag,
    OnResp && on_resp)
  {
    if (!cli->service_is_ready()) return false;
    std::weak_ptr<ControlNode> weak = std::static_pointer_cast<ControlNode>(shared_from_this());
    cli->async_send_request(req,
      [weak, tag, cb = std::forward<OnResp>(on_resp)](typename rclcpp::Client<Srv>::SharedFuture fut) {
        auto node = weak.lock();
        if (!node) return;
        try { cb(*node, fut.get()); }
        catch (const std::exception & e) { RCLCPP_WARN(node->get_logger(), "%s error: %s", tag, e.what()); }
      });
    return true;
  }

  // Callbacks & timers
  void onPos(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onState(const mavros_msgs::msg::State::SharedPtr msg);
  void onExtState(const mavros_msgs::msg::ExtendedState::SharedPtr msg);
  void onTarget(const dib_msgs::msg::LandingTarget6D::SharedPtr msg);
  void controlLoop();
  void gimbalTick();

  // Helpers
  std::pair<tf2::Vector3, tf2::Quaternion> lookupPose(double t_cam) const;
  void setMode(const std::string & mode);
  void sendCmd(uint16_t cmd, float p1 = 0.0f, float p2 = 0.0f, float p3 = 0.0f, float p4 = 0.0f, float p7 = 0.0f);
  void requestDisarm(const char * reason);
  void sendDisarm();
  void pullWaypoints();
  void syncPx4DescentParams();
  void transition(State next);
  tf2::Vector3 servoSetpoint(double z_sp, double max_step) const;
  void updateSlew(const tf2::Vector3 & target, double dt);
  double alt() const;
  double descentRate() const;
  double alignR() const;
  double descR() const;
  bool targetFresh();
  double nowSec();
  static double getYaw(const tf2::Quaternion & q);
  static double wrap(double a);
  static const char * stateName(State s);

  // Tuned params
  std::string target_topic_{"/landing/target_camera"};
  tf2::Vector3 cam_offset_{0.157, 0.0, -0.15};
  tf2::Quaternion q_cam_body_{0.0, 0.0, 0.0, 1.0};
  int ctrl_hz_{30}, land_mode_{2};
  bool align_yaw_{true};
  double yaw_slew_{0.6}, search_alt_{10.0}, final_alt_{0.2}, vel_max_{1.1}, accel_max_{1.5};
  double servo_gain_low_{0.10}, servo_gain_high_{0.20}, final_descent_rate_{0.20};
  double align_r_min_{0.12}, align_r_max_{1.2}, align_r_gain_{0.09}, align_r_bias_{0.08};
  double desc_r_min_{0.15}, desc_r_max_{1.5}, desc_r_gain_{0.12}, desc_r_bias_{0.10};
  double hacc_rad_{0.20};

  // Synced live from PX4 via /mavros/param/get (defaults used until synced)
  double mpc_land_alt1_{12.0}, mpc_land_alt2_{7.0}, mpc_land_alt3_{3.0};
  double mpc_land_crwl_{0.3}, mpc_land_speed_{0.7}, mpc_z_vel_max_dn_{1.5};
  uint8_t px4_sync_mask_{0};

  // Runtime state
  State state_{State::IDLE};
  tf2::Vector3 pos_{0.0, 0.0, 0.0}, sp_{0.0, 0.0, 0.0}, sp_prev_{0.0, 0.0, 0.0}, sp_vel_{0.0, 0.0, 0.0};
  tf2::Quaternion q_att_{0.0, 0.0, 0.0, 1.0};
  double sp_yaw_{0.0}, held_yaw_{0.0}, virtual_pad_z_{0.0}, last_wall_t_{0.0};
  std::optional<double> tag_yaw_;
  std::optional<std::pair<double, double>> target_, target_filt_;
  double rel_err_{9999.0}, last_target_t_{0.0};
  std::deque<std::tuple<double, tf2::Vector3, tf2::Quaternion>> history_;
  std::vector<mavros_msgs::msg::Waypoint> waypoints_;
  uint16_t wp_seq_{0};

  std::string mode_;
  uint8_t landed_state_{0};
  bool connected_{false}, armed_{false}, is_landing_{false}, gimbal_ready_{false};
  bool offboard_req_{false}, fallback_sent_{false}, disarm_req_{false}, auto_land_esc_{false};
  double disarm_last_t_{0.0}, disarm_first_t_{0.0};
  double approach_alt_{10.0}, start_z_sp_{10.0}, descent_z_sp_{10.0}, final_entry_z_{0.0};
  double final_t0_{0.0}, final_x_{0.0}, final_y_{0.0};
  std::optional<tf2::Vector3> hold_pos_;
  std::optional<double> wait_t0_, align_t0_, search_t0_;
  int track_cnt_{0}, align_cnt_{0}, drift_cnt_{0}, search_cnt_{0}, log_cnt_{0};

  // ROS interfaces
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_sp_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pos_;
  rclcpp::Subscription<dib_msgs::msg::LandingTarget6D>::SharedPtr sub_target_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr sub_state_;
  rclcpp::Subscription<mavros_msgs::msg::ExtendedState>::SharedPtr sub_ext_;
  rclcpp::Subscription<mavros_msgs::msg::WaypointList>::SharedPtr sub_wp_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr cli_mode_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr cli_arm_;
  rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr cli_cmd_;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr cli_pget_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr cli_pset_;
  rclcpp::Client<mavros_msgs::srv::WaypointPull>::SharedPtr cli_wp_;
  rclcpp::TimerBase::SharedPtr loop_timer_, gimbal_timer_;
};

}  // namespace precision_landing

#endif  // PRECISION_LANDING__CONTROL_NODE_HPP_
