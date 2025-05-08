#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
void
FireControlNode::updateParams()
{
  autoaim_mode_                            = this->get_parameter("autoaim_mode").as_string();
  enemy_sentry_invincible_                 = this->get_parameter("enemy_sentry_invincible").as_bool();
  allow_attack_outpost_                    = this->get_parameter("allow_attack_outpost").as_bool();
  allow_attack_engineer_                   = this->get_parameter("allow_attack_engineer").as_bool();
  lock_mode_                               = this->get_parameter("lock_mode").as_int();

  shoot_freq_.low                          = this->get_parameter("low_shoot_freq").as_int();
  shoot_freq_.mid                          = this->get_parameter("mid_shoot_freq").as_int();
  shoot_freq_.max                          = this->get_parameter("max_shoot_freq").as_int();

  shoot_params_.max_bullet_flight_time     = this->get_parameter("max_bullet_flight_time").as_double();
  shoot_params_.safe_bullet_flight_time    = this->get_parameter("safe_bullet_flight_time").as_double();
  shoot_params_.far_bullet_flight_time     = this->get_parameter("far_bullet_flight_time").as_double();
  shoot_params_.shoot_delay_time           = this->get_parameter("shoot_delay_time").as_double();
  shoot_params_.serial_delay_time          = this->get_parameter("serial_delay_time").as_double();
  shoot_params_.gimbal_follow_target       = this->get_parameter("gimbal_follow_target").as_bool();
  shoot_params_.is_trajectory              = this->get_parameter("is_trajectory").as_bool();
  shoot_params_.spinning_speed_threshold   = this->get_parameter("spinning_speed_threshold").as_double();
  shoot_params_.keep_look_time             = this->get_parameter("keep_look_time").as_double();
  shoot_params_.yaw_allow_ratio            = this->get_parameter("yaw_allow_ratio").as_double();
  shoot_params_.pitch_allow_ratio          = this->get_parameter("pitch_allow_ratio").as_double();
  shoot_params_.bullet_speed               = this->get_parameter("bullet_speed").as_double();
  shoot_params_.yaw_offset                 = this->get_parameter("yaw_offset").as_double();
  shoot_params_.pitch_offset               = this->get_parameter("pitch_offset").as_double();
  shoot_params_.target_valid_for_fire_time = this->get_parameter("target_valid_for_fire_time").as_double();

  shoot_params_.max_tracker_dist           = this->get_parameter("max_tracker_dist").as_double();
  shoot_params_.hight_shoot_dist           = this->get_parameter("hight_shoot_dist").as_double();
  shoot_params_.change_threshold_up        = this->get_parameter("change_threshold_up").as_int();
  shoot_params_.change_threshold_down      = this->get_parameter("change_threshold_down").as_int();
  shoot_params_.speed_threshold_up         = this->get_parameter("speed_threshold_up").as_double();
  shoot_params_.speed_threshold_down       = this->get_parameter("speed_threshold_down").as_double();
}

void
FireControlNode::declareParams()
{
  try
  {
    autoaim_mode_                            = this->declare_parameter<std::string>("autoaim_mode", "normal");
    enemy_sentry_invincible_                 = this->declare_parameter<bool>("enemy_sentry_invincible", true);
    allow_attack_outpost_                    = this->declare_parameter<bool>("allow_attack_outpost", true);
    allow_attack_engineer_                   = this->declare_parameter<bool>("allow_attack_engineer", true);
    lock_mode_                               = this->declare_parameter<int>("lock_mode", 0);
    this->declare_parameter<double>("min_switch_time", 5.0e-3);

    shoot_freq_.low                          = this->declare_parameter<int>("low_shoot_freq", 16);
    shoot_freq_.mid                          = this->declare_parameter<int>("mid_shoot_freq", 20);
    shoot_freq_.max                         = this->declare_parameter<int>("max_shoot_freq", 28);

    shoot_params_.max_bullet_flight_time     = this->declare_parameter<double>("max_bullet_flight_time", 0.5);
    shoot_params_.safe_bullet_flight_time    = this->declare_parameter<double>("safe_bullet_flight_time", 0.12);
    shoot_params_.far_bullet_flight_time     = this->declare_parameter<double>("far_bullet_flight_time", 0.35);
    shoot_params_.shoot_delay_time           = this->declare_parameter<double>("shoot_delay_time", 0.075);
    shoot_params_.serial_delay_time          = this->declare_parameter<double>("serial_delay_time", 0.001);
    shoot_params_.gimbal_follow_target       = this->declare_parameter<bool>("gimbal_follow_target", true);
    shoot_params_.is_trajectory              = this->declare_parameter<bool>("is_trajectory", true);
    shoot_params_.spinning_speed_threshold   = this->declare_parameter<double>("spinning_speed_threshold", 1.5*M_PI);
    shoot_params_.keep_look_time             = this->declare_parameter<double>("keep_look_time", 0.5);
    shoot_params_.yaw_allow_ratio            = this->declare_parameter<double>("yaw_allow_ratio", 1.2);
    shoot_params_.pitch_allow_ratio          = this->declare_parameter<double>("pitch_allow_ratio", 3.0);
    shoot_params_.bullet_speed               = this->declare_parameter<double>("bullet_speed", 28.0);
    shoot_params_.yaw_offset                 = this->declare_parameter<double>("yaw_offset", -0.3);
    shoot_params_.pitch_offset               = this->declare_parameter<double>("pitch_offset", -0.3);
    shoot_params_.target_valid_for_fire_time = this->declare_parameter<double>("target_valid_for_fire_time", 2);

    shoot_params_.max_tracker_dist           = this->declare_parameter<double>("max_tracker_dist", 7.0);
    shoot_params_.hight_shoot_dist           = this->declare_parameter<double>("hight_shoot_dist", 5.0);
    shoot_params_.change_threshold_up        = this->declare_parameter<int>("change_threshold_up", 4);
    shoot_params_.change_threshold_down      = this->declare_parameter<int>("change_threshold_down", 1);
    shoot_params_.speed_threshold_up         = this->declare_parameter<double>("speed_threshold_up", 2.094);
    shoot_params_.speed_threshold_down       = this->declare_parameter<double>("speed_threshold_down", 1.047);
    this->declare_parameter<std::vector<double>>("big_bullet_yaw_offsets", {0., 0., 0., 0.});
    this->declare_parameter<std::vector<double>>("big_bullet_pitch_offsets", {0., 0., 0., 0.});
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void
FireControlNode::checkParams()
{
  try
  {
    std::vector<rclcpp::Parameter> show_params = this->get_parameters({
      "autoaim_mode",
      "enemy_sentry_invincible",
      "allow_attack_outpost",
      "allow_attack_engineer",
      "lock_mode",
      "min_switch_time",
      "low_shoot_freq",
      "mid_shoot_freq",
      "max_shoot_freq",
      "max_bullet_flight_time",
      "safe_bullet_flight_time",
      "far_bullet_flight_time",
      "shoot_delay_time",
      "serial_delay_time",
      "gimbal_follow_target",
      "is_trajectory",
      "spinning_speed_threshold",
      "keep_look_time",
      "yaw_allow_ratio",
      "pitch_allow_ratio",
      "bullet_speed",
      "yaw_offset",
      "pitch_offset",
      "target_valid_for_fire_time",
      "max_tracker_dist",
      "hight_shoot_dist",
      "big_bullet_yaw_offsets",
      "big_bullet_pitch_offsets",
      "change_threshold_up",
      "change_threshold_down",
      "speed_threshold_up",
      "speed_threshold_down"});

    for (const auto & param : show_params)
    {
      RCLCPP_INFO(this->get_logger(), "%s = %s", param.get_name().c_str(), param.value_to_string().c_str());
    }
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Load Params error: %s", e.what());
  }

}
}  // namespace rm
