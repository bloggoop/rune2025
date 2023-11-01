/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 21:28:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-01 16:29:10
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/matchLightbarCouple.cpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
RecognitionNode::Status RecognitionNode::matchLightbarCouple(
  const std::shared_ptr<std::vector<LightBar>> & lightbars,
  const std::shared_ptr<std::vector<LightBarCouple>> & lightbar_couples)
{
  if (UNLIKELY(nullptr == lightbar_couples))
  {
    RCLCPP_ERROR(this->get_logger(), "Input a null point to lightbar_couples");
    return Status::ERROR;
  }
  if (UNLIKELY(true == lightbars->empty()))
  {
    RCLCPP_WARN(this->get_logger(), "The lightbars is empty");
    return Status::ERROR;
  }

  // 筛选出灯条对
<<<<<<< HEAD
  for (auto left_lightbar = lightbars->cbegin(); left_lightbar != lightbars->cend();
       ++left_lightbar)
  {
    for (auto right_lightbar = left_lightbar + 1; right_lightbar != lightbars->cend();
         ++right_lightbar)
=======
  for (std::vector<LightBar>::const_iterator left_lightbar = lightbars.cbegin();
       left_lightbar != lightbars.cend(); ++left_lightbar)
  {
    for (std::vector<LightBar>::const_iterator right_lightbar = left_lightbar + 1;
         right_lightbar != lightbars.cend(); ++right_lightbar)
>>>>>>> 432d2ae9844ded33159b2f0ccdaf35d166a56e32
    {
      cv::Point2f left_lightbar_points[4], right_lightbar_points[4];
      left_lightbar->points(left_lightbar_points);
      right_lightbar->points(right_lightbar_points);

      // 使用灯条中心点连线单位向量与灯条自身平行单位向量的夹角作为垂直度
      {
        const cv::Vec2d v0(
          left_lightbar_points[0].x - left_lightbar_points[1].x,
          left_lightbar_points[0].y - left_lightbar_points[1].y);
        const cv::Vec2d v1(
          right_lightbar->center.x - left_lightbar->center.x,
          right_lightbar->center.y - left_lightbar->center.y);
        const cv::Vec2d v0_normalize = cv::normalize(v0);
        const cv::Vec2d v1_normalize = cv::normalize(v1);

        // 垂直度筛选
        // TODO: 未更改原参数，原参数为为0.3，对应为 1.045 rad 约为 60度
        const double armor_perpendicularity_min_rad =
          cos(params_.armor_perpendicularity_min / 180.0 * CV_PI);

        if (armor_perpendicularity_min_rad < abs(v0_normalize.dot(v1_normalize)))
        {
          continue;
        }
      }

      // 左右灯条角度差
      const double angle_diff = cv::abs(left_lightbar->angle - right_lightbar->angle);
      // 左右灯条长度比
      const double left_light_length = dist2D(left_lightbar_points[0], left_lightbar_points[1]);
      const double right_light_length = dist2D(right_lightbar_points[0], right_lightbar_points[1]);
      // TODO: 为啥不用方差
      const double length_ratio = cv::max(left_light_length, right_light_length) /
                                  cv::min(left_light_length, right_light_length);

      // 左右灯条长度的平均值
      const double mean_length = (left_light_length + right_light_length) / 2.0;

      // 修正灯条角度差最大值
      if (angle_diff > params_.angle_diff_max * (1 + 0.6 * (enemy_color_ == LightColor::RED)))
      {
        continue;
      }
      if (length_ratio < params_.length_ratio_max)
      {
        continue;
      }

      // 左右灯条相距距离
      const double left_right_dist = dist2D(left_lightbar->center, right_lightbar->center);
      // 相距距离与灯条长度比值
      const double dist_length_ratio =
        left_right_dist / cv::min(left_light_length, right_light_length);

      // 修正灯条长度比例最大值
      double mean_length_dist_ratio_max_revise = params_.mean_length_dist_ratio_max;
      if (params_.lightbar_length_min > mean_length)
      {
        mean_length_dist_ratio_max_revise += 0.05 * (params_.lightbar_length_min - mean_length);
      }

      // 相距距离与灯条长度比值
      if (
        false == (params_.mean_length_dist_ratio_min < dist_length_ratio &&
                  dist_length_ratio < mean_length_dist_ratio_max_revise))
      {
        continue;
      }
      // 存入
      lightbar_couples->emplace_back(*left_lightbar, *right_lightbar);
      break;
    }
  }

  return Status::OK;
}
}  // namespace rm
