/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 21:28:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-28 20:38:14
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/matchLightbarCouple.cpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
Status RecognitionNode::matchLightbarCouple(const std::vector<LightBar> &lightbars, std::vector<LightBarCouple> *lightbar_couples)
{
    if (nullptr == lightbar_couples)
    {
        RCLCPP_ERROR(this->get_logger(), "Input a null point to lightbar_couples");
        return rm::Status::ERROR;
    }
    if (true == lightbars.empty())
    {
        RCLCPP_WARN(this->get_logger(), "The lightbars is empty");
        return rm::Status::ERROR;
    }
    ArmorMatch &armor_match_params = autoaim_params_.armor_match;

    // 筛选出灯条对
    for (auto left_lightbar = lightbars.cbegin(); left_lightbar != lightbars.cend(); ++left_lightbar)
    {
        for (auto right_lightbar = left_lightbar + 1; right_lightbar != lightbars.cend(); ++right_lightbar)
        {
            cv::Point2f left_lightbar_points[4], right_lightbar_points[4];
            left_lightbar->points(left_lightbar_points);
            right_lightbar->points(right_lightbar_points);

            const cv::Vec2d v0(
                    left_lightbar_points[0].x  - left_lightbar_points[1].x,
                    left_lightbar_points[0].y  - left_lightbar_points[1].y);
            const cv::Vec2d v1(
                    right_lightbar->center.x - left_lightbar->center.x,
                    right_lightbar->center.y - left_lightbar->center.y);
            const cv::Vec2d v0_normalize = cv::normalize(v0);
            const cv::Vec2d v1_normalize = cv::normalize(v1);

            // 垂直度筛选
            if (0.3 < abs(v0_normalize.dot(v1_normalize))) continue;

            const double left_light_length  = dist2D(left_lightbar_points[0],  left_lightbar_points[1]);
            const double right_light_length = dist2D(right_lightbar_points[0], right_lightbar_points[1]);
            const double angle_diff = cv::abs(left_lightbar->angle - right_lightbar->angle);
            // real长度比
            const double length_ratio = cv::min(left_light_length, right_light_length) /
                                        cv::max(left_light_length, right_light_length);

            // 左右灯条长度的平均值
            const double mean_length = (left_light_length + right_light_length) / 2.0;

            if (armor_match_params.LENGTH > mean_length)
            {
                armor_match_params.ANGLE_DIFF_MAX_LONG = armor_match_params.ANGLE_DIFF_MAX
                                                         + 0 * (armor_match_params.LENGTH - mean_length);
            }
            else
            {
                armor_match_params.ANGLE_DIFF_MAX_LONG = armor_match_params.ANGLE_DIFF_MAX;
            }
            // 筛选
            if ((angle_diff > armor_match_params.ANGLE_DIFF_MAX_LONG * (1 + 0.6 * (enemy_color_ == LightColor::RED)) ||
                 length_ratio < armor_match_params.LENGTH_RATIO))
            {
                continue;
            }
            // 筛选

            // 左右灯条相距距离
            const double left_right_dist = dist2D(left_lightbar->center, right_lightbar->center);
            // 相距距离与灯条长度比值
            const double dist_leight_ratio = left_right_dist / cv::min(left_light_length, right_light_length);

            if (armor_match_params.LENGTH > mean_length)
            {
                armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX_LONG = armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX
                                                                     + 0.05 * (armor_match_params.LENGTH - mean_length);
            }
            else
            {
                armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX_LONG = armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX;
            }

            if (armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX_LONG < dist_leight_ratio ||
                armor_match_params.MEAN_LENGTH_DIST_RATIO_MIN > dist_leight_ratio)
            {
                continue;
            }

            lightbar_couples->emplace_back(*left_lightbar, *right_lightbar);
        }
    }

    return rm::Status::OK;
}
}  // namespace rm
