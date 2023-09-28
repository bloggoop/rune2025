/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 14:36:54
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-28 20:37:04
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/findLightbar.cpp
 * @Description: Find Lightbar.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
Status RecognitionNode::findLightbar(const cv::Mat &binary_img, std::vector<LightBar> *lightbars)
{
    if (nullptr == lightbars)
    {
        RCLCPP_ERROR(this->get_logger(), "Input a null point to lightbars");
        return Status::ERROR;
    }
    if (true == binary_img.empty())
    {
        RCLCPP_ERROR(this->get_logger(), "Input binary_img is empty");
        return Status::ERROR;
    }

    LightbarDetect &lightbar_params = autoaim_params_.lightbar_detect;

    std::vector<std::vector<cv::Point>> light_contours;
    cv::findContours(binary_img, light_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);  // find lightbar contours

    for (const auto &light_contour : light_contours)
    {
        if (5 >= light_contour.size()) continue;

        const double contour_area = cv::contourArea(light_contour);

        if (contour_area < lightbar_params.CONTOUR_AREA_MIN ||
            contour_area > lightbar_params.CONTOUR_AREA_MAX)
        {
            continue;
        }

        const cv::RotatedRect light_rect_minArea = cv::minAreaRect(light_contour);
        const cv::RotatedRect light_rect_ellipse = cv::fitEllipse(light_contour);

        cv::Point2f light_rect_minArea_points[4];
        light_rect_minArea.points(light_rect_minArea_points);
        const double dist01 = dist2D(light_rect_minArea_points[0], light_rect_minArea_points[1]);
        const double dist12 = dist2D(light_rect_minArea_points[1], light_rect_minArea_points[2]);

        cv::RotatedRect light_rect(light_rect_minArea.center, light_rect_minArea.size, light_rect_ellipse.angle);

        if (contour_area / light_rect.size.area() < lightbar_params.CONTOUR_FIT_DEGREE_MIN * (1 - 0.3 * (enemy_color_ == LightColor::RED)))
        {
            continue;
        }

        if (140.0 > light_rect.angle && 40.0 < light_rect.angle)
        {
            continue;
        }

        if (90.0 < light_rect.angle)
        {
                light_rect.angle -= 180.0;
        }

        cv::RotatedRect light_rect_rebuild;
        if (dist01 > dist12)
        {
            light_rect_rebuild = cv::RotatedRect(light_rect.center, light_rect.size, light_rect.angle);

            if (light_rect_rebuild.size.height < lightbar_params.LENGTH)
            {
                lightbar_params.CONTOUR_H_W_RATIO_MIN_LONG = lightbar_params.CONTOUR_H_W_RATIO_MIN
                                                             - 0.075 * (lightbar_params.LENGTH - light_rect.size.height);
            }
            else
            {
                lightbar_params.CONTOUR_H_W_RATIO_MIN_LONG = lightbar_params.CONTOUR_H_W_RATIO_MIN;
            }

            if (light_rect_rebuild.size.height / light_rect_rebuild.size.width < lightbar_params.CONTOUR_H_W_RATIO_MIN_LONG ||
                light_rect_rebuild.size.height / light_rect_rebuild.size.width > lightbar_params.CONTOUR_H_W_RATIO_MAX)
            {
                continue;
            }
        }
        else
        {
            light_rect.angle += 90.0;
            cv::Point2f light_rect_points[4];
            light_rect.points(light_rect_points);
            light_rect_rebuild = cv::RotatedRect(light_rect_points[0], light_rect_points[1], light_rect_points[2]);

            if (light_rect_rebuild.size.height < lightbar_params.LENGTH)
                lightbar_params.CONTOUR_H_W_RATIO_MIN_LONG = lightbar_params.CONTOUR_H_W_RATIO_MIN - 0.075 * (lightbar_params.LENGTH - light_rect_rebuild.size.height);
            else
                lightbar_params.CONTOUR_H_W_RATIO_MIN_LONG = lightbar_params.CONTOUR_H_W_RATIO_MIN;

            if (light_rect_rebuild.size.height / light_rect_rebuild.size.width < lightbar_params.CONTOUR_H_W_RATIO_MIN_LONG ||
                light_rect_rebuild.size.height / light_rect_rebuild.size.width > lightbar_params.CONTOUR_H_W_RATIO_MAX)
            {
                continue;
            }
        }
        // 颜色筛选
        if (enemy_color_ != judgeColor(channel_imgs_, light_rect_rebuild)) continue;

        RCLCPP_INFO(this->get_logger(), "Find lightbar");
        lightbars->emplace_back(light_rect_rebuild);
    }
    std::ranges::sort(*lightbars, [](const LightBar &left, const LightBar &right)
                                    {return left.center.x < right.center.x;});

    // 150 167 60
    for (auto &lighbar : *lightbars)
    {
        cv::Point2f lightbar_points[4];
        lighbar.points(lightbar_points);
        for (int i = 0; i < 4; ++i)
        {
            cv::line(debug_img_, lightbar_points[i], lightbar_points[(i+1)%4], cv::Scalar(150, 167, 60), 2);
        }
    }

    return rm::Status::OK;
}
}  // namespace rm
