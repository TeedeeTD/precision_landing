#ifndef PRECISION_LANDING__CONTROL_NODE_HPP_
#define PRECISION_LANDING__CONTROL_NODE_HPP_

#include <dib_msgs/msg/landing_target6_d.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/waypoint_list.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/command_long.hpp>
#include <mavros_msgs/srv/param_get.hpp>
#include <mavros_msgs/srv/param_set.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <mavros_msgs/srv/waypoint_pull.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

namespace precision_landing
{

enum class PrecLandState
{
  IDLE,
  START,
  HORIZONTAL_APPROACH,
  DESCEND_ABOVE_TARGET,
  FINAL_APPROACH,
  SEARCH,
  TARGET_LOST,
  FALLBACK,
  DONE
};

class ControlNode : public rclcpp::Node
{
public:
  explicit ControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  template<typename T>
  T declare_and_get(const std::string & name, const T & default_val)
  {
    return this->has_parameter(name)
      ? this->get_parameter(name).get_value<T>()
      : this->declare_parameter<T>(name, default_val);
  }

  // Callbacks
  void on_pos(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void on_state(const mavros_msgs::msg::State::SharedPtr msg);
  void on_ext_state(const mavros_msgs::msg::ExtendedState::SharedPtr msg);
  void on_waypoints(const mavros_msgs::msg::WaypointList::SharedPtr msg);
  void on_target(const dib_msgs::msg::LandingTarget6D::SharedPtr msg);

  // Main timers
  void control_loop();
  void gimbal_tick();
  void query_px4_params();

  // FSM handlers
  void st_idle();
  void st_start();
  void st_horizontal_approach();
  void st_descend_above_target();
  void st_final_approach();
  void st_search();
  void st_target_lost();
  void st_fallback();
  void st_done();
  void transition(PrecLandState new_state);
  static bool can_transition(PrecLandState from, PrecLandState to);
  static const char * state_name(PrecLandState s);

  // MAVROS helpers
  void pull_waypoints_immediately();
  void set_mode(const std::string & mode);
  void send_command(
    uint16_t command, float p1 = 0.0f, float p2 = 0.0f, float p3 = 0.0f,
    float p4 = 0.0f, float p5 = 0.0f, float p6 = 0.0f, float p7 = 0.0f);
  void disarm();
  void set_px4_param_float(const std::string & param_id, float value);
  void publish_static_transform(const std::string & camera_frame);

  // Math & gates
  std::pair<tf2::Vector3, tf2::Quaternion> get_historical_state(double time) const;
  static double get_yaw(const tf2::Quaternion & q);
  static double wrap_angle(double angle);
  static double circular_mean(const std::vector<double> & angles);
  double compute_locked_yaw(const std::vector<double> & yaw_buf) const;
  void update_yaw();
  tf2::Vector3 camera_to_enu(double cam_x, double cam_y, const tf2::Quaternion & q_att) const;
  tf2::Vector3 calculate_visual_setpoint(double z_sp, double max_step) const;
  double current_descent_rate() const;
  tf2::Vector3 apply_slew_rate(const tf2::Vector3 & target_sp, double dt);
  double get_alt() const;
  double get_servo_gain() const;
  double get_align_r() const;
  double get_descent_r() const;
  double get_reject_r() const;
  bool is_target_fresh();
  double now_sec();

  // Parameters
  double camera_x_to_body_east_sign_{1.0};
  double camera_y_to_body_north_sign_{-1.0};
  std::string camera_yaw_frame_{"body"};
  double camera_offset_x_{0.157};
  double camera_offset_y_{0.0};
  double camera_offset_z_{-0.15};
  double camera_mount_roll_{180.0};
  double camera_mount_pitch_{0.0};
  double camera_mount_yaw_{-90.0};
  std::string target_topic_{"/landing/target_camera"};

  bool align_yaw_to_tag_{true};
  double tag_yaw_sign_{1.0};
  double tag_yaw_offset_{0.0};
  double yaw_slew_rate_{0.6};
  int yaw_lock_samples_{30};
  double yaw_lock_alt_{7.0};
  double yaw_lock_alt_2_{3.0};
  double yaw_lock_timeout_{10.0};
  int yaw_lock_min_samples_{10};

  int land_mode_{2};
  double abort_alt_param_{0.3};
  double final_alt_param_{0.2};
  double final_approach_timeout_{8.0};
  double final_descent_rate_{0.2};
  double final_align_step_{0.05};

  int ctrl_hz_{30};
  double target_timeout_{5.0};
  int tracking_confirm_{10};
  int align_confirm_{10};
  double align_timeout_{10.0};
  double search_timeout_{10.0};
  int max_search_{3};
  double hacc_rad_{0.20};
  double max_align_step_{0.45};
  double max_descent_step_{0.35};
  double servo_gain_high_{0.20};
  double servo_gain_low_{0.10};
  double sp_vel_max_{1.1};
  double sp_accel_max_{1.5};

  double mpc_land_alt1_{12.0};
  double mpc_land_alt2_{7.0};
  double mpc_land_alt_crawl_{2.0};
  double mpc_z_vel_max_dn_{1.5};
  double mpc_land_speed_{0.7};
  double mpc_land_crwl_{0.3};
  double high_alt_{8.0};
  double low_alt_{5.0};

  double align_r_min_{0.12};
  double align_r_max_{1.2};
  double align_r_gain_{0.09};
  double align_r_bias_{0.08};
  double desc_r_min_{0.15};
  double desc_r_max_{1.5};
  double desc_r_gain_{0.12};
  double desc_r_bias_{0.10};
  double reject_r_min_{1.0};
  double reject_r_max_{5.0};
  double reject_r_gain_{0.50};

  double target_loss_grace_{1.5};
  double low_alt_max_err_{0.1};
  double search_alt_{10.0};
  double search_alt_max_{11.0};

  // Runtime state
  PrecLandState state_{PrecLandState::IDLE};
  tf2::Vector3 pos_enu_{0.0, 0.0, 0.0};
  tf2::Quaternion q_att_{0.0, 0.0, 0.0, 1.0};
  tf2::Vector3 sp_enu_{0.0, 0.0, 0.0};
  tf2::Vector3 sp_prev_{0.0, 0.0, 0.0};
  tf2::Vector3 sp_prev_vel_{0.0, 0.0, 0.0};

  double sp_yaw_{0.0};
  double held_yaw_{0.0};
  std::optional<double> tag_yaw_abs_;
  bool yaw_locked_{false};
  std::vector<double> yaw_lock_buf_;
  bool yaw_realign_complete_{false};
  int realign_cnt_{0};
  int yaw_lock_stage_{0};
  double yaw_lock_stage_start_{0.0};

  double final_approach_start_{0.0};
  double final_approach_entry_z_{0.0};
  double final_x_{0.0};
  double final_y_{0.0};
  double last_loop_run_time_{0.0};
  double virtual_pad_z_{0.0};
  static constexpr double kEmaAlphaPad = 0.2;

  std::string current_mode_;
  uint8_t landed_state_{0};
  bool is_landing_{false};
  bool armed_{false};
  bool mavros_connected_{false};
  bool disarm_requested_{false};
  double disarm_attempt_time_{0.0};
  double disarm_attempt_time_first_{0.0};
  bool auto_land_fallback_sent_{false};

  std::optional<std::pair<double, double>> target_enu_;
  std::optional<std::pair<double, double>> target_enu_filtered_;
  double target_rel_norm_{9999.0};
  double last_pose_time_{0.0};
  int tracking_count_{0};
  std::deque<std::tuple<double, tf2::Vector3, tf2::Quaternion>> history_;
  std::vector<mavros_msgs::msg::Waypoint> waypoints_;
  uint16_t current_wp_seq_{0};

  int centered_count_{0};
  int descent_drift_count_{0};
  double descent_z_sp_{10.0};
  int target_counter_{0};
  std::optional<double> search_start_;
  std::optional<double> align_start_;
  int search_cnt_{0};
  double approach_alt_{10.0};
  double start_z_sp_{10.0};
  std::optional<double> target_lost_start_;
  PrecLandState target_lost_from_{PrecLandState::HORIZONTAL_APPROACH};
  std::optional<tf2::Vector3> land_hold_pos_;
  bool gimbal_configured_{false};
  bool offboard_activated_{false};
  bool tf_static_published_{false};

  // ROS interfaces
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_sp_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_state_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pos_;
  rclcpp::Subscription<dib_msgs::msg::LandingTarget6D>::SharedPtr sub_target_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr sub_state_;
  rclcpp::Subscription<mavros_msgs::msg::ExtendedState>::SharedPtr sub_ext_state_;
  rclcpp::Subscription<mavros_msgs::msg::WaypointList>::SharedPtr sub_waypoints_;

  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
  rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr cmd_client_;
  rclcpp::Client<mavros_msgs::srv::ParamGet>::SharedPtr param_get_client_;
  rclcpp::Client<mavros_msgs::srv::ParamSet>::SharedPtr param_set_client_;
  rclcpp::Client<mavros_msgs::srv::WaypointPull>::SharedPtr wp_pull_client_;

  rclcpp::TimerBase::SharedPtr loop_timer_;
  rclcpp::TimerBase::SharedPtr gimbal_timer_;
  rclcpp::TimerBase::SharedPtr param_timer_;
};

}  // namespace precision_landing

#endif  // PRECISION_LANDING__CONTROL_NODE_HPP_
