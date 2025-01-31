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
  loadParams();
  if (num_classifier_)
  {
    num_classifier_->classifier_threshold() = params_.classifier_threshold;
  }
}

template<typename T>
const rclcpp::ParameterValue default_value = rclcpp::ParameterValue(T{});

void
RecognitionNode::declareParams()
{
  try
  {
    using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;

    const ParamsMap debug_params{
      {"debug",               default_value<bool>},
      {"src",                 default_value<bool>},
      {"rec",                 default_value<bool>},
      {"classifier_input",    default_value<bool>},
      {"lightbar_area",       default_value<bool>},
      {"lightbar_fit_degree", default_value<bool>},
      {"lightbar_angle",      default_value<bool>},
      {"lightbar_h_w_ratio",  default_value<bool>},
      {"enemy_lightbar",      default_value<bool>},
      {"perpendicularity",    default_value<bool>},
      {"angle_diff",          default_value<bool>},
      {"length_ratio",        default_value<bool>},
      {"dist_length_ratio",   default_value<bool>},
      {"classifier",          default_value<bool>}
    };
    this->declare_parameters("debug", debug_params);

    const ParamsMap params{
      {"lightbar_color",             default_value<std::string>},
      {"binarization_threshold_min", default_value<double>},
      {"find_contour_method",        default_value<std::string>},
      {"contour_h_w_ratio_min",      default_value<double>},
      {"contour_h_w_ratio_max",      default_value<double>},
      {"contour_area_min",           default_value<double>},
      {"contour_area_max",           default_value<double>},
      {"contour_fit_degree_min",     default_value<double>},
      {"lightbar_length_min",        default_value<double>},
      {"angle_diff_max",             default_value<double>},
      {"length_ratio_min",           default_value<double>},
      {"mean_length_dist_ratio_min", default_value<double>},
      {"mean_length_dist_ratio_max", default_value<double>},
      {"armor_perpendicularity_max", default_value<double>},
      {"lightbar_length",            default_value<double>},
      {"small_armor_width",          default_value<double>},
      {"big_armor_width",            default_value<double>},
      {"model_01_path",              default_value<std::string>},
      {"model_cla8_path",            default_value<std::string>},
      {"model_all_path",             default_value<std::string>},
      {"classifier_threshold",       default_value<double>},
      {"is_use_buffer",               default_value<bool>}
    };
    this->declare_parameters("", params);

    const ParamsMap pub_params{
      {"sub_image_topic_name",                  default_value<std::string>},
      {"sub_camera_info_topic_name",            default_value<std::string>},
      {"pub_armors_topic_name",                 default_value<std::string>},
      {"pub_debug_src_topic_name",              default_value<std::string>},
      {"pub_debug_rec_topic_name",              default_value<std::string>},
      {"pub_debug_classifier_input_topic_name", default_value<std::string>},
      {"pub_debug_expense_topic_name",          default_value<std::string>}
    };
    this->declare_parameters("", pub_params);
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void
RecognitionNode::loadParams()
{
  debug_                                  = this->get_parameter("debug.debug").as_bool();
  debug_params_.src                       = this->get_parameter("debug.src").as_bool();
  debug_params_.rec                       = this->get_parameter("debug.rec").as_bool();
  debug_params_.classifier_input          = this->get_parameter("debug.classifier_input").as_bool();
  debug_params_.lightbar_area             = this->get_parameter("debug.lightbar_area").as_bool();
  debug_params_.lightbar_fit_degree       = this->get_parameter("debug.lightbar_fit_degree").as_bool();
  debug_params_.lightbar_angle            = this->get_parameter("debug.lightbar_angle").as_bool();
  debug_params_.lightbar_h_w_ratio        = this->get_parameter("debug.lightbar_h_w_ratio").as_bool();
  debug_params_.enemy_lightbar            = this->get_parameter("debug.enemy_lightbar").as_bool();
  debug_params_.perpendicularity          = this->get_parameter("debug.perpendicularity").as_bool();
  debug_params_.angle_diff                = this->get_parameter("debug.angle_diff").as_bool();
  debug_params_.length_ratio              = this->get_parameter("debug.length_ratio").as_bool();
  debug_params_.dist_length_ratio         = this->get_parameter("debug.dist_length_ratio").as_bool();
  debug_params_.classifier                = this->get_parameter("debug.classifier").as_bool();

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

  const std::unordered_map<std::string, ContourModes> mode_map = {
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

  model_path_.model_01                    = this->get_parameter("model_01_path").as_string();
  model_path_.model_cla8                  = this->get_parameter("model_cla8_path").as_string();
  model_path_.model_all                   = this->get_parameter("model_all_path").as_string();

  params_.classifier_threshold            = this->get_parameter("classifier_threshold").as_double();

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
}

void
RecognitionNode::checkParams()
{
  try
  {
    const auto params_name = this->list_parameters({}, 1).names;
    if (params_name.empty())
    {
      RCLCPP_WARN(this->get_logger(), "No Parameters Loaded.");
      return;
    }

    std::vector<rclcpp::Parameter> show_params = this->get_parameters(params_name);
    for (const auto& param : show_params)
    {
      RCLCPP_DEBUG(this->get_logger(), "%s = %s", param.get_name().c_str(), param.value_to_string().c_str());
    }
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Load Params error: %s", e.what());
  }
}
}  // namespace rm
