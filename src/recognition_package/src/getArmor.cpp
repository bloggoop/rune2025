/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-29 20:17:40
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-26 20:06:36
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
    if (true == lightbar_couples.empty())
    {
        RCLCPP_WARN(this->get_logger(), "The lightbar_couples is empty");
        return rm::Status::ERROR;
    }
    // 遍历灯条对
    for (auto &lightbar_couple : lightbar_couples)
    {
        const std::array<cv::Point2f, 4> lightbar_couple_angle_points =
        {
            cv::Point2f(lightbar_couple.left_lightbar.center.x  - cos(CV_PI * (lightbar_couple.left_lightbar.angle  + 90.0) / 180.0) * lightbar_couple.left_lightbar.size.height  / 2.0, lightbar_couple.left_lightbar.center.y  - sin(CV_PI * (lightbar_couple.left_lightbar.angle  + 90.0) / 180.0) * lightbar_couple.left_lightbar.size.height  / 2.0),
            cv::Point2f(lightbar_couple.right_lightbar.center.x - cos(CV_PI * (lightbar_couple.right_lightbar.angle + 90.0) / 180.0) * lightbar_couple.right_lightbar.size.height / 2.0, lightbar_couple.right_lightbar.center.y - sin(CV_PI * (lightbar_couple.right_lightbar.angle + 90.0) / 180.0) * lightbar_couple.right_lightbar.size.height / 2.0),
            cv::Point2f(lightbar_couple.right_lightbar.center.x + cos(CV_PI * (lightbar_couple.right_lightbar.angle + 90.0) / 180.0) * lightbar_couple.right_lightbar.size.height / 2.0, lightbar_couple.right_lightbar.center.y + sin(CV_PI * (lightbar_couple.right_lightbar.angle + 90.0) / 180.0) * lightbar_couple.right_lightbar.size.height / 2.0),
            cv::Point2f(lightbar_couple.left_lightbar.center.x  + cos(CV_PI * (lightbar_couple.left_lightbar.angle  + 90.0) / 180.0) * lightbar_couple.left_lightbar.size.height  / 2.0, lightbar_couple.left_lightbar.center.y  + sin(CV_PI * (lightbar_couple.left_lightbar.angle  + 90.0) / 180.0) * lightbar_couple.left_lightbar.size.height  / 2.0)
        };

        const std::array<cv::Point2d, 4> armor_angle_points =
        {
            cv::Point2d(lightbar_couple.left_lightbar.center.x  - cos(CV_PI * (lightbar_couple.left_lightbar.angle  + 90.0) / 180.0) * lightbar_couple.left_lightbar.size.height,  lightbar_couple.left_lightbar.center.y  - sin(CV_PI * (lightbar_couple.left_lightbar.angle  + 90.0) / 180.0) * lightbar_couple.left_lightbar.size.height),
            cv::Point2d(lightbar_couple.right_lightbar.center.x - cos(CV_PI * (lightbar_couple.right_lightbar.angle + 90.0) / 180.0) * lightbar_couple.right_lightbar.size.height, lightbar_couple.right_lightbar.center.y - sin(CV_PI * (lightbar_couple.right_lightbar.angle + 90.0) / 180.0) * lightbar_couple.right_lightbar.size.height),
            cv::Point2d(lightbar_couple.right_lightbar.center.x + cos(CV_PI * (lightbar_couple.right_lightbar.angle + 90.0) / 180.0) * lightbar_couple.right_lightbar.size.height, lightbar_couple.right_lightbar.center.y + sin(CV_PI * (lightbar_couple.right_lightbar.angle + 90.0) / 180.0) * lightbar_couple.right_lightbar.size.height),
            cv::Point2d(lightbar_couple.left_lightbar.center.x  + cos(CV_PI * (lightbar_couple.left_lightbar.angle  + 90.0) / 180.0) * lightbar_couple.left_lightbar.size.height,  lightbar_couple.left_lightbar.center.y  + sin(CV_PI * (lightbar_couple.left_lightbar.angle  + 90.0) / 180.0) * lightbar_couple.left_lightbar.size.height)
        };

        int armor_label = 0;
        double armor_label_confidence = 0.0;
        if (true != num_classifier_->classify(channel_imgs_[1], armor_angle_points, armor_label, armor_label_confidence))
        {
            continue;
        }


        const ArmorSize armor_size = judgeArmorSize(lightbar_couple_angle_points);
        const std::array<cv::Point3f, 4> &object_points =
        ArmorSize::SMALL == armor_size ? OBJECT_SMALL_ARMOR : OBJECT_BIG_ARMOR;

        cv::Mat r_vec, t_vec;
        if (true != solve_->solvePnP(object_points, lightbar_couple_angle_points, r_vec, t_vec))
        {
            continue;
        }

        Armor armor;
        armor.angle_points = armor_angle_points;
        armor.armor_label = ArmorLabel(armor_label);
        armor.label_confidencel = armor_label_confidence;
        armor.t_vec = t_vec;
        armor.r_vec = r_vec;
        armor.armor_size = armor_size;
        armor.time_stamp = this->now();

        armors->emplace_back(armor);
    }

    return rm::Status::OK;
}
}  // namespace rm
