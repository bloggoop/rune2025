/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-04-10 11:00:00
* @FilePath: src/tracker/include/tracker/CV_Model/params.hpp
* @Description: Update Params from ROS2 Parameters.
*
* Copyright (c) 2024 by Zheng Junzhe, All Rights Reserved.
*/

#include "tracker/CV_Model/CV_Model.hpp"

namespace rm::tracker
{
void CV_Model::declareParams()
{
  try
  {
    using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
    using P = rclcpp::ParameterValue;

    const ParamsMap params{
      {"debug",                                     P(false)},
      {"cv_model_chi_square_threshold",             P(0.0)},
      {"cv_model_process_sigma_x",                  P(0.0)},
      {"cv_model_process_sigma_y",                  P(0.0)},
      {"cv_model_process_sigma_z",                  P(0.0)},
      {"cv_model_measurement_sigma_x",              P(0.0)},
      {"cv_model_measurement_sigma_phi",            P(0.0)},
      {"cv_model_measurement_sigma_theta",          P(0.0)},
      {"cv_model_one_armor_chi_square_threshold",   P(0.0)},
      {"cv_model_three_armor_chi_square_threshold", P(0.0)},
      {"cv_model_four_armor_chi_square_threshold",  P(0.0)},
      {"pub_odom_units_topic_name",                 P("")},
      {"pub_odom_tracked_units_topic_name",         P("")},
      {"sub_camera_units_topic_name",               P("")},
      {"sub_odom_units_topic_name",                 P("")},
      {"sub_camera2odom_topic_name",                P("")},
      {"debug_topic",                               P("")}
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

void CV_Model::paramsUpdater()
{
  debug_ = this->get_parameter("debug").as_bool();

  // SubUnits_topicname_ = this->get_parameter("sub_units_topic_name").as_string();
  PubOdomUnits_topicname_ = this->get_parameter("pub_odom_units_topic_name").as_string();
  PubOdomTrackedUnits_topicname_ = this->get_parameter("pub_odom_tracked_units_topic_name").as_string();
}

void CV_Model::checkParams()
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
