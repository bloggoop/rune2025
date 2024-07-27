/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-10-31 00:02:22
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/src/paramsControl.cpp
 * @Description: Update Params from ROS2 Parameters.
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
void
RecognitionNode::paramsUpdater()
{
  // clang-format off
  debug_                                  = this->get_parameter("debug").as_bool();
  debug_params_.src                       = this->get_parameter("debug_src").as_bool();
  debug_params_.rec                       = this->get_parameter("debug_rec").as_bool();
  debug_params_.classifier_input          = this->get_parameter("debug_classifier_input").as_bool();
  debug_params_.lightbar_area             = this->get_parameter("debug_lightbar_area").as_bool();
  debug_params_.lightbar_fit_degree       = this->get_parameter("debug_lightbar_fit_degree").as_bool();
  debug_params_.lightbar_angle            = this->get_parameter("debug_lightbar_angle").as_bool();
  debug_params_.lightbar_h_w_ratio        = this->get_parameter("debug_lightbar_h_w_ratio").as_bool();
  debug_params_.enemy_lightbar            = this->get_parameter("debug_enemy_lightbar").as_bool();
  debug_params_.perpendicularity          = this->get_parameter("debug_perpendicularity").as_bool();
  debug_params_.angle_diff                = this->get_parameter("debug_angle_diff").as_bool();
  debug_params_.length_ratio              = this->get_parameter("debug_length_ratio").as_bool();
  debug_params_.dist_length_ratio         = this->get_parameter("debug_dist_length_ratio").as_bool();
  debug_params_.classifier                = this->get_parameter("debug_classifier").as_bool();

  const auto enemy_color_str = this->get_parameter("lightbar_color").as_string();
  if ("Red" == enemy_color_str)
  {
    enemy_color_ = LightColor::RED;
  }
  else if ("Blue" == enemy_color_str)
  {
    enemy_color_ = LightColor::BLUE;
  }
  else
  {
    throw std::out_of_range("Enemy Lightbar Color is not in range!");
  }
  enemy_color_ = ("Red" == enemy_color_str) ? LightColor::RED : LightColor::BLUE;

  params_.binarization_threshold_min      = this->get_parameter("binarization_threshold_min").as_double();

  static std::unordered_map<std::string, ContourModes> mode_map = {
    {"CHAIN_APPROX_NONE",      cv::CHAIN_APPROX_NONE},
    {"CHAIN_APPROX_SIMPLE",    cv::CHAIN_APPROX_SIMPLE},
    {"CHAIN_APPROX_TC89_KCOS", cv::CHAIN_APPROX_TC89_KCOS},
    {"CHAIN_APPROX_TC89_L1",   cv::CHAIN_APPROX_TC89_L1}};
  params_.find_contours_mode              = mode_map.at(this->get_parameter("find_contour_method").as_string());
  params_.contour_h_w_ratio_min           = this->get_parameter("contour_h_w_ratio_min").as_double();
  params_.contour_h_w_ratio_max           = this->get_parameter("contour_h_w_ratio_max").as_double();
  params_.contour_area_min                = this->get_parameter("contour_area_min").as_double();
  params_.contour_area_max                = this->get_parameter("contour_area_max").as_double();
  params_.contour_fit_degree_min          = this->get_parameter("contour_fit_degree_min").as_double();
  params_.lightbar_length_min             = this->get_parameter("lightbar_length_min").as_double();
  params_.angle_diff_max                  = this->get_parameter("angle_diff_max").as_double();
  params_.length_ratio_min                = this->get_parameter("length_ratio_min").as_double();
  params_.mean_length_dist_ratio_min      = this->get_parameter("mean_length_dist_ratio_min").as_double();
  params_.mean_length_dist_ratio_max      = this->get_parameter("mean_length_dist_ratio_max").as_double();
  params_.armor_perpendicularity_max      = this->get_parameter("armor_perpendicularity_max").as_double();

  params_.classifier_threshold            = this->get_parameter("classifier_threshold").as_double();
  num_classifier_->classifier_threshold() = params_.classifier_threshold;

  params_.lightbar_length                 = this->get_parameter("lightbar_length").as_double();
  params_.small_armor_width               = this->get_parameter("small_armor_width").as_double();
  params_.big_armor_width                 = this->get_parameter("big_armor_width").as_double();

  // 小装甲板3D点
  params_.small_armor_object = {
    cv::Point3f(
      static_cast<float>(-params_.small_armor_width / 2.0),
      static_cast<float>(-params_.lightbar_length   / 2.0),
      0.0),
    cv::Point3f(
      static_cast<float>( params_.small_armor_width / 2.0),
      static_cast<float>(-params_.lightbar_length   / 2.0),
      0.0),
    cv::Point3f(
      static_cast<float>( params_.small_armor_width / 2.0),
      static_cast<float>( params_.lightbar_length   / 2.0),
      0.0),
    cv::Point3f(
      static_cast<float>(-params_.small_armor_width  / 2.0),
      static_cast<float>( params_.lightbar_length    / 2.0),
      0.0)};
  // 大装甲板3D点
  params_.big_armor_object = {
    cv::Point3f(
      static_cast<float>(-params_.big_armor_width / 2.0),
      static_cast<float>(-params_.lightbar_length / 2.0),
      0.0),
    cv::Point3f(
      static_cast<float>(params_.big_armor_width  / 2.0),
      static_cast<float>(-params_.lightbar_length / 2.0),
      0.0),
    cv::Point3f(
      static_cast<float>(params_.big_armor_width / 2.0),
      static_cast<float>(params_.lightbar_length / 2.0),
      0.0),
    cv::Point3f(
      static_cast<float>(-params_.big_armor_width / 2.0),
      static_cast<float>(params_.lightbar_length  / 2.0),
      0.0)};

    // 订阅-发布话题名
    sub_image_topic_name_                   = this->get_parameter("sub_image_topic_name").as_string();
    sub_camera_info_topic_name_             = this->get_parameter("sub_camera_info_topic_name").as_string();
    pub_armors_topic_name_                  = this->get_parameter("pub_armors_topic_name").as_string();
    pub_debug_src_topic_name_               = this->get_parameter("pub_debug_src_topic_name").as_string();
    pub_debug_rec_topic_name_               = this->get_parameter("pub_debug_rec_topic_name").as_string();
    pub_debug_classifier_input_topic_name_  = this->get_parameter("pub_debug_classifier_input_topic_name").as_string();
    pub_debug_expense_topic_name_           = this->get_parameter("pub_debug_expense_topic_name").as_string();

  // clang-format on
}

void
RecognitionNode::declareParams()
{
  try
  {
    // clang-format off
    debug_                                  = this->declare_parameter<bool>("debug", false);
    debug_params_.src                       = this->declare_parameter<bool>("debug_src", false);
    debug_params_.rec                       = this->declare_parameter<bool>("debug_rec", false);
    debug_params_.classifier_input          = this->declare_parameter<bool>("debug_classifier_input", false);
    debug_params_.lightbar_area             = this->declare_parameter<bool>("debug_lightbar_area", false);
    debug_params_.lightbar_fit_degree       = this->declare_parameter<bool>("debug_lightbar_fit_degree", false);
    debug_params_.lightbar_angle            = this->declare_parameter<bool>("debug_lightbar_angle", false);
    debug_params_.lightbar_h_w_ratio        = this->declare_parameter<bool>("debug_lightbar_h_w_ratio", false);
    debug_params_.enemy_lightbar            = this->declare_parameter<bool>("debug_enemy_lightbar", false);
    debug_params_.perpendicularity          = this->declare_parameter<bool>("debug_perpendicularity", false);
    debug_params_.angle_diff                = this->declare_parameter<bool>("debug_angle_diff", false);
    debug_params_.length_ratio              = this->declare_parameter<bool>("debug_length_ratio", false);
    debug_params_.dist_length_ratio         = this->declare_parameter<bool>("debug_dist_length_ratio", false);
    debug_params_.classifier                = this->declare_parameter<bool>("debug_classifier", false);

    const auto enemy_color_str = this->declare_parameter("lightbar_color", "Blue");
    enemy_color_ = ("Red" == enemy_color_str) ? LightColor::RED : LightColor::BLUE;

    params_.binarization_threshold_min      = this->declare_parameter<double>("binarization_threshold_min", 0.0);
    static std::unordered_map<std::string, ContourModes> mode_map = {
    {"CHAIN_APPROX_NONE",      cv::CHAIN_APPROX_NONE},
    {"CHAIN_APPROX_SIMPLE",    cv::CHAIN_APPROX_SIMPLE},
    {"CHAIN_APPROX_TC89_KCOS", cv::CHAIN_APPROX_TC89_KCOS},
    {"CHAIN_APPROX_TC89_L1",   cv::CHAIN_APPROX_TC89_L1}};
    params_.find_contours_mode              = mode_map.at(this->declare_parameter("find_contour_method", "CHAIN_APPROX_NONE"));
    params_.contour_h_w_ratio_min           = this->declare_parameter<double>("contour_h_w_ratio_min", 0.0);
    params_.contour_h_w_ratio_max           = this->declare_parameter<double>("contour_h_w_ratio_max", 0.0);
    params_.contour_area_min                = this->declare_parameter<double>("contour_area_min", 0.0);
    params_.contour_area_max                = this->declare_parameter<double>("contour_area_max", 0.0);
    params_.contour_fit_degree_min          = this->declare_parameter<double>("contour_fit_degree_min", 0.0);
    params_.lightbar_length_min             = this->declare_parameter<double>("lightbar_length_min", 0.0);
    params_.angle_diff_max                  = this->declare_parameter<double>("angle_diff_max", 0.0);
    params_.length_ratio_min                = this->declare_parameter<double>("length_ratio_min", 0.0);
    params_.mean_length_dist_ratio_min      = this->declare_parameter<double>("mean_length_dist_ratio_min", 0.0);
    params_.mean_length_dist_ratio_max      = this->declare_parameter<double>("mean_length_dist_ratio_max", 0.0);
    params_.armor_perpendicularity_max      = this->declare_parameter<double>("armor_perpendicularity_max", 0.0);

    params_.lightbar_length                 = this->declare_parameter<double>("lightbar_length", 0.0);
    params_.small_armor_width               = this->declare_parameter<double>("small_armor_width", 0.0);
    params_.big_armor_width                 = this->declare_parameter<double>("big_armor_width", 0.0);

    model_path_.model_01                    = this->declare_parameter("model_01_path", "");
    model_path_.model_cla8                  = this->declare_parameter("model_cla8_path", "");
    model_path_.model_all                   = this->declare_parameter("model_all_path", "");
    params_.classifier_threshold            = this->declare_parameter<double>("classifier_threshold", 0.0);

    // 订阅-发布话题名
    sub_image_topic_name_                   = this->declare_parameter("sub_image_topic_name",                  "");
    sub_camera_info_topic_name_             = this->declare_parameter("sub_camera_info_topic_name",            "");
    pub_armors_topic_name_                  = this->declare_parameter("pub_armors_topic_name",                 "");
    pub_debug_src_topic_name_               = this->declare_parameter("pub_debug_src_topic_name",              "");
    pub_debug_rec_topic_name_               = this->declare_parameter("pub_debug_rec_topic_name",              "");
    pub_debug_classifier_input_topic_name_  = this->declare_parameter("pub_debug_classifier_input_topic_name", "");
    pub_debug_expense_topic_name_           = this->declare_parameter("pub_debug_expense_topic_name",          "");
    // clang-format on
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void
RecognitionNode::checkParams()
{
  try
  {
    // clang-format off
    std::vector<rclcpp::Parameter> show_params = this->get_parameters(
      {"debug",
       "debug_src",
       "debug_rec",
       "debug_classifier_input",
       "debug_lightbar_area",
       "debug_lightbar_fit_degree",
       "debug_lightbar_angle",
       "debug_lightbar_h_w_ratio",
       "debug_enemy_lightbar",
       "debug_perpendicularity",
       "debug_angle_diff",
       "debug_length_ratio",
       "debug_dist_length_ratio",
       "debug_classifier",
       "binarization_threshold_min",
       "find_contour_method",
       "contour_h_w_ratio_min",
       "contour_h_w_ratio_max",
       "contour_area_min",
       "contour_area_max",
       "contour_fit_degree_min",
       "lightbar_length_min",
       "lightbar_color",
       "angle_diff_max",
       "length_ratio_min",
       "mean_length_dist_ratio_min",
       "mean_length_dist_ratio_max",
       "armor_perpendicularity_max",
       "lightbar_length",
       "small_armor_width",
       "big_armor_width",
       "model_01_path",
       "model_cla8_path",
       "model_all_path",
       "classifier_threshold",
       "sub_image_topic_name",
       "sub_camera_info_topic_name",
       "pub_armors_topic_name",
       "pub_debug_src_topic_name",
       "pub_debug_rec_topic_name",
       "pub_debug_classifier_input_topic_name",
       "pub_debug_expense_topic_name"});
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
