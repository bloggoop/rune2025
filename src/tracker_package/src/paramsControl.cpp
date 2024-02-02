/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-10-31 00:02:22
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/tracker_package/src/paramsControl.cpp
 * @Description: Update Params from ROS2 Parameters.
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "tracker_package/tracker_node.hpp"

namespace rm
{
void
TrackerNode::paramsUpdater()
{
  // clang-format off
  debug_                                             = this->get_parameter("debug").as_bool();
  filter_params_.system_model_noise.sigma_x          = this->get_parameter("process_sigma_x").as_double();
  filter_params_.system_model_noise.sigma_y          = this->get_parameter("process_sigma_y").as_double();
  filter_params_.system_model_noise.sigma_z          = this->get_parameter("process_sigma_z").as_double();
  filter_params_.measurement_model_noise.sigma_x     = this->get_parameter("measurement_sigma_x").as_double();
  filter_params_.measurement_model_noise.sigma_phi   = this->get_parameter("measurement_sigma_phi").as_double();
  filter_params_.measurement_model_noise.sigma_theta = this->get_parameter("measurement_sigma_theta").as_double();

//    // 订阅-发布话题名
//    sub_image_topic_name_                   = this->get_parameter("sub_image_topic_name").as_string();
//    sub_camera_info_topic_name_             = this->get_parameter("sub_camera_info_topic_name").as_string();
//    pub_armors_topic_name_                  = this->get_parameter("pub_armors_topic_name").as_string();
//    pub_debug_src_topic_name_               = this->get_parameter("pub_debug_src_topic_name").as_string();
//    pub_debug_rec_topic_name_               = this->get_parameter("pub_debug_rec_topic_name").as_string();
//    pub_debug_classifier_input_topic_name_  = this->get_parameter("pub_debug_classifier_input_topic_name").as_string();
//    pub_debug_expense_topic_name_           = this->get_parameter("pub_debug_expense_topic_name").as_string();

  // clang-format on
}

void
TrackerNode::declareParams()
{
  try
  {
    // clang-format off
    debug_                                             = this->declare_parameter<bool>("debug", false);
    filter_params_.system_model_noise.sigma_x          = this->declare_parameter<double>("process_sigma_x");
    filter_params_.system_model_noise.sigma_y          = this->declare_parameter<double>("process_sigma_y");
    filter_params_.system_model_noise.sigma_z          = this->declare_parameter<double>("process_sigma_z");
    filter_params_.measurement_model_noise.sigma_x     = this->declare_parameter<double>("measurement_sigma_x");
    filter_params_.measurement_model_noise.sigma_phi   = this->declare_parameter<double>("measurement_sigma_phi");
    filter_params_.measurement_model_noise.sigma_theta = this->declare_parameter<double>("measurement_sigma_theta");

//    // 订阅-发布话题名
//    sub_image_topic_name_                   = this->declare_parameter("sub_image_topic_name",                  "");
//    sub_camera_info_topic_name_             = this->declare_parameter("sub_camera_info_topic_name",            "");
//    pub_armors_topic_name_                  = this->declare_parameter("pub_armors_topic_name",                 "");
//    pub_debug_src_topic_name_               = this->declare_parameter("pub_debug_src_topic_name",              "");
//    pub_debug_rec_topic_name_               = this->declare_parameter("pub_debug_rec_topic_name",              "");
//    pub_debug_classifier_input_topic_name_  = this->declare_parameter("pub_debug_classifier_input_topic_name", "");
//    pub_debug_expense_topic_name_           = this->declare_parameter("pub_debug_expense_topic_name",          "");
    // clang-format on
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void
TrackerNode::checkParams()
{
  try
  {
    // clang-format off
    std::vector<rclcpp::Parameter> show_params = this->get_parameters(
      {"debug",
       "process_sigma_x",
       "process_sigma_y",
       "process_sigma_z",
       "measurement_sigma_x",
       "measurement_sigma_theta",
       "measurement_sigma_phi"});
    // clang-format on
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
  catch (const rclcpp::exceptions::ParameterNotDeclaredException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Load Params error: %s", e.what());
  }
}
}  // namespace rm
