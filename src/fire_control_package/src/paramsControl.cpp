#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
void
FireControlNode::updateParams()
{
  bullet_params.bullet_v                   = this->get_parameter("bullet_v").as_double();
  bullet_params.bullet_m                   = this->get_parameter("bullet_m").as_double();
  bullet_params.bullet_r                   = this->get_parameter("bullet_r").as_double();
  bullet_params.g                          = this->get_parameter("g").as_double();
  bullet_params.rho                        = this->get_parameter("rho").as_double();
  bullet_params.mu                         = this->get_parameter("mu").as_double();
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
  shoot_params_.is_new_or_old              = this->get_parameter("is_new_or_old").as_bool();
  shoot_params_.spinning_speed_threshold_up   = this->get_parameter("spinning_speed_threshold_up").as_double();
  shoot_params_.spinning_speed_threshold_down  = this->get_parameter("spinning_speed_threshold_down").as_double();
  shoot_params_.keep_look_time             = this->get_parameter("keep_look_time").as_double();
  shoot_params_.yaw_allow_ratio            = this->get_parameter("yaw_allow_ratio").as_double();
  shoot_params_.pitch_allow_ratio          = this->get_parameter("pitch_allow_ratio").as_double();
  shoot_params_.yaw_offset                 = this->get_parameter("yaw_offset").as_double();
  shoot_params_.pitch_offset               = this->get_parameter("pitch_offset").as_double();
  shoot_params_.target_valid_for_fire_time = this->get_parameter("target_valid_for_fire_time").as_double();

  shoot_params_.max_tracker_dist           = this->get_parameter("max_tracker_dist").as_double();
  shoot_params_.hight_shoot_dist           = this->get_parameter("hight_shoot_dist").as_double();
  shoot_params_.change_threshold_up        = this->get_parameter("change_threshold_up").as_int();
  shoot_params_.change_threshold_down      = this->get_parameter("change_threshold_down").as_int();
  shoot_params_.speed_four_or_two_up       = this->get_parameter("speed_four_or_two_up").as_double();
  shoot_params_.speed_four_or_two_down     = this->get_parameter("speed_four_or_two_down").as_double();
  shoot_params_.speed_threshold_up         = this->get_parameter("speed_threshold_up").as_double();
  shoot_params_.speed_threshold_down       = this->get_parameter("speed_threshold_down").as_double();
  bullet_solve_ = std::make_shared<BulletSolveType>(bullet_params);
  
  shoot_params_.is_use_trajectory_plan       = this->get_parameter("is_use_trajectory_plan").as_bool();
  shoot_params_.is_use_friction_compensation = this->get_parameter("is_use_trajectory_plan").as_bool();
  plan_params_.yaw_ddot_limit                = this->get_parameter("yaw_ddot_limit").as_double();
  plan_params_.pitch_ddot_limit              = this->get_parameter("pitch_ddot_limit").as_double();
  plan_params_.plan_horizon                  = this->get_parameter("plan_horizon").as_int();
  plan_params_.plan_dt                       = this->get_parameter("plan_dt").as_double();
  plan_params_.open_fire_cost                = this->get_parameter("open_fire_cost").as_double();
  plan_params_.cease_fire_cost               = this->get_parameter("cease_fire_cost").as_double();
  plan_params_.yaw_rotational_inertia        = this->get_parameter("yaw_rotational_inertia").as_double();
  plan_params_.pitch_rotational_inertia      = this->get_parameter("pitch_rotational_inertia").as_double();
  plan_params_.yaw_motor_torque_constant     = this->get_parameter("yaw_motor_torque_constant").as_double();
  plan_params_.pitch_motor_torque_constant   = this->get_parameter("pitch_motor_torque_constant").as_double();
}

void
FireControlNode::declareParams()
{
  try
  {
    using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
    using P = rclcpp::ParameterValue;

    const ParamsMap params{
      {"bullet_v",                      P(23.0)},
      {"bullet_m",                      P(0.0032)},
      {"bullet_r",                      P(0.0085)},
      {"g",                             P(9.8)},
      {"rho",                           P(1.225)},
      {"mu",                            P(0.47)},
      {"autoaim_mode",                  P("normal")},
      {"is_new_or_old",                 P{true}},
      {"enemy_sentry_invincible",       P(true)},
      {"allow_attack_outpost",          P(true)},
      {"allow_attack_engineer",         P(true)},
      {"lock_mode",                     P(0)},
      {"min_switch_time",               P(5.0e-3)},
      {"low_shoot_freq",                P(16)},
      {"mid_shoot_freq",                P(20)},
      {"max_shoot_freq",                P(28)},
      {"max_bullet_flight_time",        P(0.5)},
      {"safe_bullet_flight_time",       P(0.12)},
      {"far_bullet_flight_time",        P(0.35)},
      {"shoot_delay_time",              P(0.075)},
      {"serial_delay_time",             P(0.001)},
      {"gimbal_follow_target",          P(true)},
      {"spinning_speed_threshold_up",   P(11.0)},
      {"spinning_speed_threshold_down", P(9.0)},
      {"keep_look_time",                P(0.5)},
      {"yaw_allow_ratio",               P(1.2)},
      {"pitch_allow_ratio",             P(3.0)},
      {"yaw_offset",                    P(0.0)},
      {"pitch_offset",                  P(0.0)},
      {"target_valid_for_fire_time",    P(2.0)},
      {"max_tracker_dist",              P(7.0)},
      {"hight_shoot_dist",              P(5.0)},
      {"change_threshold_up",           P{4}},
      {"change_threshold_down",         P{1}},
      {"speed_four_or_two_up",          P(3.1*M_PI)},
      {"speed_four_or_two_down",        P(3.0*M_PI)},
      {"speed_threshold_up",            P(2.094)},
      {"speed_threshold_down",          P(1.047)},
      {"is_use_trajectory_plan",        P(true)},
      {"is_use_friction_compensation",  P(false)},
      {"yaw_ddot_limit",                P(110.0)},
      {"pitch_ddot_limit",              P(50.0)},
      {"plan_horizon",                  P(60)},
      {"plan_dt",                       P(0.005)},
      {"open_fire_cost",                P(0.05)},
      {"cease_fire_cost",               P(0.05)},
      {"yaw_rotational_inertia",        P(0.017464)},
      {"pitch_rotational_inertia",      P(0.017464)},
      {"yaw_motor_torque_constant",     P(0.741)},
      {"pitch_motor_torque_constant",   P(0.741)}
    };

    declare_parameters("", params);

  }
  catch (const std::runtime_error& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void
FireControlNode::checkParams()
{
  try
  {
    const auto params_name = list_parameters({}, 1).names;
    if (params_name.empty())
    {
      RCLCPP_ERROR(get_logger(), "No Parameters Loaded.");
      exit(101);
    }

    const auto show_params = get_parameters(params_name);

    for (const auto& param : show_params)
    {
      RCLCPP_INFO(get_logger(), "%s = %s", param.get_name().c_str(), param.value_to_string().c_str());
    }
  }
  catch(const rclcpp::exceptions::ParameterNotDeclaredException& e)
  {
    RCLCPP_ERROR(get_logger(), "Load Params error: %s", e.what());
    exit(101);
  }
}
}  // namespace rm
