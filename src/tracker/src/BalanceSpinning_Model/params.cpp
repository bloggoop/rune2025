/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-04-10 11:00:00
* @FilePath: src/tracker/include/tracker/BalanceSpinning_Model/params.hpp
* @Description: Update Params from ROS2 Parameters.
*
* Copyright (c) 2024 by Zheng Junzhe, All Rights Reserved.
*/

#include "tracker/BalanceSpinning_Model/BalanceSpinning_Model.hpp"

namespace rm::tracker
{
void BalanceSpinning_Model::declareParams()
{
  try
  {
    debug_ = this->declare_parameter<bool>("debug", false);
    this->declare_parameter<double>("balance_spinning_model_chi_square_threshold", 0.0);
    this->declare_parameter<double>("balance_spinning_model_process_sigma_x", 0.0);
    this->declare_parameter<double>("balance_spinning_model_process_sigma_y", 0.0);
    this->declare_parameter<double>("balance_spinning_model_process_sigma_z", 0.0);
    this->declare_parameter<double>("balance_spinning_model_process_sigma_alpha", 0.0);
    this->declare_parameter<double>("balance_spinning_model_process_sigma_r", 0.0);
    this->declare_parameter<double>("balance_spinning_model_measurement_sigma_x", 0.0);
    this->declare_parameter<double>("balance_spinning_model_measurement_sigma_theta", 0.0);
    this->declare_parameter<double>("balance_spinning_model_measurement_sigma_phi", 0.0);
    this->declare_parameter<double>("balance_spinning_model_measurement_sigma_alpha", 0.0);


    // SubUnits_topicname_ = this->declare_parameter<std::string>("sub_units_topic_name", "");
    PubOdomUnits_topicname_ = this->declare_parameter<std::string>("pub_odom_units_topic_name", "");
    PubOdomTrackedUnits_topicname_ = this->declare_parameter<std::string>("pub_odom_tracked_units_topic_name", "");
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void BalanceSpinning_Model::paramsUpdater()
{
  debug_ = this->get_parameter("debug").as_bool();

  // SubCameraUnits_topicname_ = this->get_parameter("sub_units_topic_name").as_string();
  PubOdomUnits_topicname_ = this->get_parameter("pub_odom_units_topic_name").as_string();
  PubOdomTrackedUnits_topicname_ = this->get_parameter("pub_odom_tracked_units_topic_name").as_string();
}

void BalanceSpinning_Model::checkParams()
{
  try
  {
    std::vector<rclcpp::Parameter> show_params = this->get_parameters(
      {"debug",
      "balance_spinning_model_chi_square_threshold",
      "balance_spinning_model_process_sigma_x",
      "balance_spinning_model_process_sigma_y",
      "balance_spinning_model_process_sigma_z",
      "balance_spinning_model_process_sigma_alpha",
      "balance_spinning_model_process_sigma_r",
      "balance_spinning_model_measurement_sigma_x",
      "balance_spinning_model_measurement_sigma_theta",
      "balance_spinning_model_measurement_sigma_phi",
      "balance_spinning_model_measurement_sigma_alpha",
      // "sub_units_topic_name",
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
