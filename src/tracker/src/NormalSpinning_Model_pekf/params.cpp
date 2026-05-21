/*
* @Author: fulkthejulian@gmail.com
* @Date: 2025-12-27 11:00:00
* @FilePath: src/tracker/include/tracker/NormalSpinning_Model_pekf/params.hpp
* @Description: Update Params from ROS2 Parameters.
*
* Copyright (c) 2025 by Yu Dian (Wings of Dream), All Rights Reserved.
*/

#include "tracker/NormalSpinning_Model_pekf/NormalSpinning_Model_pekf.hpp"

namespace rm::tracker
{
void NormalSpinning_Model_pekf::declareParams()
{
  try
  {
    using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
    using P = rclcpp::ParameterValue;

    const ParamsMap params{
      {"debug",                                           P(false)},
      {"normal_spinning_model_pekf_chi_square_threshold",    P(0.0)},
      {"normal_spinning_model_pekf_process_sigma_x",         P(0.0)},
      {"normal_spinning_model_pekf_process_sigma_y",         P(0.0)},
      {"normal_spinning_model_pekf_process_sigma_z",         P(0.0)},
      {"normal_spinning_model_pekf_process_sigma_pz",        P(0.0)},
      {"normal_spinning_model_pekf_process_sigma_alpha",     P(0.0)},
      {"normal_spinning_model_pekf_process_sigma_r",         P(0.0)},
      {"normal_spinning_model_pekf_measurement_k_base",      P(0.0)},
      {"normal_spinning_model_pekf_measurement_k_distance",  P(0.0)},
      {"normal_spinning_model_pekf_measurement_k_angle",     P(0.0)},
      {"normal_spinning_model_pekf_measurement_k_x",         P(0.0)},
      {"normal_spinning_model_pekf_measurement_k_y",         P(0.0)},
      {"normal_spinning_model_pekf_measurement_k_theta",     P(0.0)},
      {"normal_spinning_model_pekf_measurement_k_height",    P(0.0)},
      {"normal_spinning_model_pekf_measurement_k",           P(0.0)},
      {"normal_spinning_model_pekf_measurement_r_uv_at_1m",              P(0.0)},
      {"normal_spinning_model_pekf_measurement_r_uv_min",                P(0.0)},
      // {"normal_spinning_model_pekf_windows_size",            P(0.0)},
      // {"normal_spinning_model_pekf_min_sample",              P(0.0)},
      // {"normal_spinning_model_pekf_min_pair_samples",        P(0.0)},
      // {"normal_spinning_model_pekf_optimize_internal",       P(0.0)},
      // {"normal_spinning_model_pekf_ceres_max_iterations",    P(0.0)},
      {"normal_spinning_model_pekf_measurement_sigma_r",     P(0.0)},
      {"normal_spinning_model_pekf_measurement_sigma_theta", P(0.0)},
      {"normal_spinning_model_pekf_measurement_sigma_phi",   P(0.0)},
      {"normal_spinning_model_pekf_measurement_sigma_alpha", P(0.0)},
      {"pub_odom_units_topic_name",                          P("")},
      {"pub_odom_tracked_units_topic_name",                  P("")},
      {"sub_recognition_units_topic_name",                   P("")},
      {"sub_camera_info_topic_name",                         P("")},
      {"sub_camera2odom_topic_name",                         P("")},
      {"sub_odom_units_topic_name",                          P("")},
    };
    declare_parameters("", params);

    debug_ = this->get_parameter("debug").as_bool();
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
    exit(101);
  }
}

void NormalSpinning_Model_pekf::paramsUpdater()
{
  debug_ = this->get_parameter("debug").as_bool();

  // SubCameraUnits_topicname_ = this->get_parameter("sub_units_topic_name").as_string();
  PubOdomUnits_topicname_ = this->get_parameter("pub_odom_units_topic_name").as_string();
  PubOdomTrackedUnits_topicname_ = this->get_parameter("pub_odom_tracked_units_topic_name").as_string();
}

void NormalSpinning_Model_pekf::checkParams()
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
} // namespace rm::tracker