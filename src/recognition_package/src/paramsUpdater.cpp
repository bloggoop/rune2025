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
  params_.length_ratio_max = this->get_parameter("length_ratio_max").as_double();
  params_.mean_length_dist_ratio_min =
    this->get_parameter("mean_length_dist_ratio_min").as_double();
  params_.mean_length_dist_ratio_max =
    this->get_parameter("mean_length_dist_ratio_max").as_double();
  params_.blue_length_scale = this->get_parameter("blue_length_scale").as_double();
  params_.red_length_scale = this->get_parameter("red_length_scale").as_double();
  params_.dnn_threshold = this->get_parameter("dnn_threshold").as_double();
  params_.armor_perpendicularity_min =
    this->get_parameter("armor_perpendicularity_min").as_double();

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

  return;
}

}  // namespace rm
