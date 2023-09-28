/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-29 20:17:40
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-28 20:35:23
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/getArmor.cpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
Status RecognitionNode::getArmor(const std::vector<LightBarCouple> &lightbar_couples, std::vector<Armor> *armors)
{
    if (nullptr == armors)
    {
        RCLCPP_ERROR(this->get_logger(), "Input a null point to armors");
        return Status::ERROR;
    }
    if (true == lightbar_couples.empty())
    {
        RCLCPP_WARN(this->get_logger(), "Input lightbar_couples is empty");
        return rm::Status::ERROR;
    }
    // 遍历灯条对
    for (auto &lightbar_couple : lightbar_couples)
    {
        Armor armor;
        armor.time_stamp = this->now();
        const LightBar &l = lightbar_couple.left_lightbar;
        const LightBar &r = lightbar_couple.right_lightbar;
        armor.lightbar_angle_points =
            {cv::Point2f(
                    l.center.x - cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height  / 2.0,
                    l.center.y - sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height  / 2.0),
             cv::Point2f(
                    r.center.x - cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0,
                    r.center.y - sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0),
             cv::Point2f(
                    r.center.x + cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0,
                    r.center.y + sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0),
             cv::Point2f(
                    l.center.x + cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height  / 2.0,
                    l.center.y + sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height  / 2.0)};
        armor.armor_size = judgeArmorSize(armor.lightbar_angle_points);
        const std::array<cv::Point3f, 4> &object_points =
                ArmorSize::SMALL == armor.armor_size ? OBJECT_SMALL_ARMOR : OBJECT_BIG_ARMOR;

        if (true != solve_->solvePnP(object_points, armor.lightbar_angle_points, &armor.t_vec, &armor.r_vec))
        {
            RCLCPP_WARN(this->get_logger(), "SolvePnP error");
            continue;
        }
        armor.armor_angle_points =
            {cv::Point2d(
                    l.center.x - cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height,
                    l.center.y - sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height),
             cv::Point2d(
                    r.center.x - cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height,
                    r.center.y - sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height),
             cv::Point2d(
                    r.center.x + cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height,
                    r.center.y + sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height),
             cv::Point2d(
                    l.center.x + cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height,
                    l.center.y + sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height)};
        int armor_label = 0;
        if (true != num_classifier_->classify(channel_imgs_[1], armor.armor_angle_points, &armor_label, &armor.label_confidencel))
        {
            RCLCPP_WARN(this->get_logger(), "Number classify error");
            continue;
        }
        armor.armor_label = ArmorLabel(armor_label);
        armors->emplace_back(armor);
        // 画图Debug
        {
        cv::line(debug_img_, armor.lightbar_angle_points[0], armor.lightbar_angle_points[1], cv::Scalar(255, 0, 0), 2);
        cv::line(debug_img_, armor.lightbar_angle_points[1], armor.lightbar_angle_points[2], cv::Scalar(255, 0, 0), 2);
        cv::line(debug_img_, armor.lightbar_angle_points[2], armor.lightbar_angle_points[3], cv::Scalar(255, 0, 0), 2);
        cv::line(debug_img_, armor.lightbar_angle_points[3], armor.lightbar_angle_points[0], cv::Scalar(255, 0, 0), 2);
        cv::circle(debug_img_, armor.lightbar_angle_points[0], 2, cv::Scalar(0, 0, 255), 2);
        cv::circle(debug_img_, armor.lightbar_angle_points[1], 5, cv::Scalar(0, 0, 255), 2);
        cv::circle(debug_img_, armor.lightbar_angle_points[2], 8, cv::Scalar(0, 0, 255), 2);
        cv::circle(debug_img_, armor.lightbar_angle_points[3], 11, cv::Scalar(0, 0, 255), 2);
        cv::drawFrameAxes(debug_img_, camera_info_.camera_matrix, camera_info_.dist_coeffs, armor.r_vec, armor.t_vec, 50);
        }
    }

    return rm::Status::OK;
}
}  // namespace rm
