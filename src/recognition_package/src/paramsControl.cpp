/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-10-31 00:02:22
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-10-31 02:00:01
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/paramsUpdater.cpp
 * @Description: Update Params
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
void RecognitionNode::paramsUpdater()
{
  params_.binarization_threshold_min =
    this->get_parameter("binarization_threshold_min").as_double();

  params_.contour_h_w_ratio_min = this->get_parameter("contour_h_w_ratio_min").as_double();
  params_.contour_h_w_ratio_max = this->get_parameter("contour_h_w_ratio_max").as_double();
  params_.contour_area_min = this->get_parameter("contour_area_min").as_double();
  params_.contour_area_max = this->get_parameter("contour_area_max").as_double();
  params_.contour_fit_degree_min = this->get_parameter("contour_fit_degree_min").as_double();
  params_.lightbar_length_min = this->get_parameter("lightbar_length_min").as_double();
  params_.angle_diff_max = this->get_parameter("angle_diff_max").as_double();
  params_.length_ratio_min = this->get_parameter("length_ratio_min").as_double();
  params_.mean_length_dist_ratio_min =
    this->get_parameter("mean_length_dist_ratio_min").as_double();
  params_.mean_length_dist_ratio_max =
    this->get_parameter("mean_length_dist_ratio_max").as_double();
  params_.dnn_threshold = this->get_parameter("dnn_threshold").as_double();
  params_.armor_perpendicularity_max =
    this->get_parameter("armor_perpendicularity_max").as_double();

  params_.lightbar_length = this->get_parameter("lightbar_length").as_double();
  params_.small_armor_width = this->get_parameter("small_armor_width").as_double();
  params_.big_armor_width = this->get_parameter("big_armor_width").as_double();

  // 小装甲板3D点
  params_.small_armor_object = {
    cv::Point3f(-params_.small_armor_width / 2.0, -params_.lightbar_length / 2.0, 0.0),
    cv::Point3f(params_.small_armor_width / 2.0, -params_.lightbar_length / 2.0, 0.0),
    cv::Point3f(params_.small_armor_width / 2.0, params_.lightbar_length / 2.0, 0.0),
    cv::Point3f(-params_.small_armor_width / 2.0, params_.lightbar_length / 2.0, 0.0)};
  // 大装甲板3D点
  params_.big_armor_object = {
    cv::Point3f(-params_.big_armor_width / 2.0, -params_.lightbar_length / 2.0, 0.0),
    cv::Point3f(params_.big_armor_width / 2.0, -params_.lightbar_length / 2.0, 0.0),
    cv::Point3f(params_.big_armor_width / 2.0, params_.lightbar_length / 2.0, 0.0),
    cv::Point3f(-params_.big_armor_width / 2.0, params_.lightbar_length / 2.0, 0.0)};

  num_classifier_->classifier_threshold() =
    this->get_parameter("classifier_threshold").as_double();
}

void RecognitionNode::declareParams()
{
  try
  {
    debug_ = this->declare_parameter<bool>("debug", false);

    params_.binarization_threshold_min =
      this->declare_parameter<double>("binarization_threshold_min", 0.0);
    params_.contour_h_w_ratio_min = this->declare_parameter<double>("contour_h_w_ratio_min", 0.0);
    params_.contour_h_w_ratio_max = this->declare_parameter<double>("contour_h_w_ratio_max", 0.0);
    params_.contour_area_min = this->declare_parameter<double>("contour_area_min", 0.0);
    params_.contour_area_max = this->declare_parameter<double>("contour_area_max", 0.0);
    params_.contour_fit_degree_min = this->declare_parameter<double>("contour_fit_degree_min", 0.0);
    params_.lightbar_length_min = this->declare_parameter<double>("lightbar_length_min", 0.0);
    params_.angle_diff_max = this->declare_parameter<double>("angle_diff_max", 0.0);
    params_.length_ratio_min = this->declare_parameter<double>("length_ratio_min", 0.0);
    params_.mean_length_dist_ratio_min =
      this->declare_parameter<double>("mean_length_dist_ratio_min", 0.0);
    params_.mean_length_dist_ratio_max =
      this->declare_parameter<double>("mean_length_dist_ratio_max", 0.0);
    params_.dnn_threshold = this->declare_parameter<double>("dnn_threshold", 0.0);
    params_.armor_perpendicularity_max =
      this->declare_parameter<double>("armor_perpendicularity_max", 0.0);

    params_.lightbar_length = this->declare_parameter<double>("lightbar_length", 55.0);
    params_.small_armor_width = this->declare_parameter<double>("small_armor_width", 135.0);
    params_.big_armor_width = this->declare_parameter<double>("big_armor_width", 229.0);

    num_classifier_->classifier_threshold() =
      this->declare_parameter<double>("classifier_threshold", 0.6);
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void RecognitionNode::checkParams()
{
  try
  {
    std::vector<rclcpp::Parameter> show_params = this->get_parameters(
      {"debug", "binarization_threshold_min", "contour_h_w_ratio_min", "contour_h_w_ratio_max",
       "contour_area_min", "contour_area_max", "contour_fit_degree_min", "lightbar_length_min",
       "angle_diff_max", "length_ratio_min", "mean_length_dist_ratio_min",
       "mean_length_dist_ratio_max", "dnn_threshold", "armor_perpendicularity_max",
       "lightbar_length", "small_armor_width", "big_armor_width", "classifier_threshold"});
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
    }
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Load Params error: %s", e.what());
  }
}
}  // namespace rm
