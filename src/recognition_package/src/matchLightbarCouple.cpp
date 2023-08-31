/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 21:28:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-01 02:18:58
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/matchLightbarCouple.cpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
    Status RecognitionNode::matchLightbarCouple(const std::vector<LightBar> &lightbars, std::vector<LightBarCouple> &lightbar_couples)
    {
        ArmorMatch &armor_match_params = autoaim_params.armor_match;

        for (auto left_lightbar = lightbars.begin(); left_lightbar != lightbars.end(); ++left_lightbar)
        {
            for (auto right_lightbar = left_lightbar + 1; right_lightbar != lightbars.end(); ++right_lightbar)
            {
                const LightBar &k_left_lightbar = *left_lightbar;
                const LightBar &k_right_lightbar = *right_lightbar;

                cv::Point2f left_lightbar_points[4], right_lightbar_points[4];
                k_left_lightbar.points(left_lightbar_points);
                k_right_lightbar.points(right_lightbar_points);

                cv::Vec2d v0(left_lightbar_points[0].x  - left_lightbar_points[1].x,  left_lightbar_points[0].y  - left_lightbar_points[1].y);
                cv::Vec2d v1(right_lightbar_points[0].x - right_lightbar_points[1].x, right_lightbar_points[0].y - right_lightbar_points[1].y);
                cv::Vec2d v0_normalize = cv::normalize(v0);
                cv::Vec2d v1_normalize = cv::normalize(v1);

                if (0.3 < abs(v0_normalize.dot(v1_normalize)))
                    continue;

                const double left_light_length  = dist2D(left_lightbar_points[0],  left_lightbar_points[1]);
                const double right_light_length = dist2D(right_lightbar_points[0], right_lightbar_points[1]);
                const double angle_diff = cv::abs(k_left_lightbar.angle - k_right_lightbar.angle);
                // real长度比
                const double length_ratio = cv::min(left_light_length, right_light_length) / cv::max(left_light_length, right_light_length);

                // 左右灯条长度的平均值
                const double mean_length = (left_light_length + right_light_length) / 2.0;

                if (armor_match_params.LENGTH > mean_length)
                    armor_match_params.ANGLE_DIFF_MAX_LONG = armor_match_params.ANGLE_DIFF_MAX + 0 * (armor_match_params.LENGTH - mean_length);
                else
                {
                    armor_match_params.ANGLE_DIFF_MAX_LONG = armor_match_params.ANGLE_DIFF_MAX;
                }
                // 筛选
                if ((angle_diff > armor_match_params.ANGLE_DIFF_MAX_LONG * (1 + 0.6 * (enemy_color == LightColor::RED)) ||
                     length_ratio < armor_match_params.LENGTH_RATIO))
                {
                    continue;
                }
                // 筛选

                // 左右灯条相距距离
                const double left_right_dist = dist2D(k_left_lightbar.center, k_right_lightbar.center);
                // 相距距离与灯条长度比值
                const double dist_leight_ratio = left_right_dist / cv::min(left_light_length, right_light_length);

                if (armor_match_params.LENGTH > mean_length)
                    armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX_LONG = armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX + 0.05 * (armor_match_params.LENGTH - mean_length);
                else
                {
                    armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX_LONG = armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX;
                }

                if (armor_match_params.MEAN_LENGTH_DIST_RATIO_MAX_LONG < dist_leight_ratio ||
                    armor_match_params.MEAN_LENGTH_DIST_RATIO_MIN > dist_leight_ratio)
                {
                    continue;
                }

                lightbar_couples.emplace_back(k_left_lightbar, k_right_lightbar);
            }
        }

        return rm::Status::OK;
    }
}