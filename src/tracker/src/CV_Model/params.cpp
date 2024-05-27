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
    debug_ = this->declare_parameter<bool>("debug", false);
    this->declare_parameter<double>("cv_model_chi_square_threshold", 0.0);
    this->declare_parameter<double>("cv_model_process_sigma_x", 0.0);
    this->declare_parameter<double>("cv_model_process_sigma_y", 0.0);
    this->declare_parameter<double>("cv_model_process_sigma_z", 0.0);
    this->declare_parameter<double>("cv_model_measurement_sigma_x", 0.0);
    this->declare_parameter<double>("cv_model_measurement_sigma_phi", 0.0);
    this->declare_parameter<double>("cv_model_measurement_sigma_theta", 0.0);
    this->declare_parameter<double>("cv_model_one_armor_chi_square_threshold", 0.0);
    this->declare_parameter<double>("cv_model_two_armor_chi_square_threshold", 0.0);
    this->declare_parameter<double>("cv_model_three_armor_chi_square_threshold", 0.0);
    this->declare_parameter<double>("cv_model_four_armor_chi_square_threshold", 0.0);


    // SubUnits_topicname_ = this->declare_parameter<std::string>("sub_units_topic_name", "");
    PubOdomUnits_topicname_ = this->declare_parameter<std::string>("pub_odom_units_topic_name", "");
    PubOdomTrackedUnits_topicname_ = this->declare_parameter<std::string>("pub_odom_tracked_units_topic_name", "");
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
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
    std::vector<rclcpp::Parameter> show_params = this->get_parameters(
      {"debug",
       "cv_model_chi_square_threshold",
       "cv_model_one_armor_chi_square_threshold",
       "cv_model_two_armor_chi_square_threshold",
       "cv_model_three_armor_chi_square_threshold",
       "cv_model_four_armor_chi_square_threshold",
       "cv_model_process_sigma_x",
       "cv_model_process_sigma_y",
       "cv_model_process_sigma_z",
       "cv_model_measurement_sigma_x",
       "cv_model_measurement_sigma_theta",
       "cv_model_measurement_sigma_phi",
      //  "sub_units_topic_name",
       "pub_odom_units_topic_name",
       "pub_odom_tracked_units_topic_name"});

    for (const auto & param : show_params)
    {
      if ("double" == param.get_type_name())
      {
        RCLCPP_INFO(this->get_logger(), "%s = %f", param.get_name().c_str(), param.as_double());
      }
      else if ("bool" == param.get_type_name())
      {
        RCLCPP_INFO(this->get_logger(), "%s = %d", param.get_name().c_str(), param.as_bool());
      }
      else if ("string" == param.get_type_name())
      {
        RCLCPP_INFO(this->get_logger(), "%s = %s", param.get_name().c_str(), param.as_string().c_str());
      }
    }
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Load Params error: %s", e.what());
  }
}
} // namespace rm::tracker
