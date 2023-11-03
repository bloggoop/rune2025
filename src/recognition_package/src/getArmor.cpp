/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-29 20:17:40
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-01 16:44:16
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/getArmor.cpp
 * @Description: Get Armor.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
RecognitionNode::Status RecognitionNode::getArmor(
  const std::shared_ptr<std::vector<LightBarCouple>> & lightbar_couples,
  const std::shared_ptr<std::vector<Armor>> & armors)
{
  // 检查输入
  if (UNLIKELY(nullptr == armors))
  {
    RCLCPP_ERROR(this->get_logger(), "Input a null point to armors");
    return Status::ERROR;
  }
  if (UNLIKELY(true == lightbar_couples->empty()))
  {
    RCLCPP_WARN(this->get_logger(), "Input lightbar_couples is empty");
    return Status::ERROR;
  }

  // 遍历灯条对
  for (const auto & lightbar_couple : *lightbar_couples)
  {
    Armor armor;
    armor.time_stamp = this->now();
    const LightBar & l = lightbar_couple.left_lightbar;
    const LightBar & r = lightbar_couple.right_lightbar;
    // 计算装甲板灯条对的角点在图像上的位置
    armor.lightbar_angle_points = {
      cv::Point2f(
        l.center.x - cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height / 2.0,
        l.center.y - sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height / 2.0),
      cv::Point2f(
        r.center.x - cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0,
        r.center.y - sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0),
      cv::Point2f(
        r.center.x + cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0,
        r.center.y + sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0),
      cv::Point2f(
        l.center.x + cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height / 2.0,
        l.center.y + sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height / 2.0)};

    // 判断装甲板尺寸种类
    armor.armor_size = judgeArmorSize(armor.lightbar_angle_points);

    // 求解装甲板的旋转矩阵和平移矩阵
    const std::array<cv::Point3f, 4> & object_points =
      ArmorSize::SMALL == armor.armor_size ? params_.small_armor_object : params_.big_armor_object;

    const bool solve_ok = solve_->solvePnP(object_points, armor.lightbar_angle_points, &armor.r_vec, &armor.t_vec);
    if (!solve_ok)
    {
      RCLCPP_WARN(this->get_logger(), "SolvePnP error");
      continue;
    }

    // 计算装甲板角点在图像上的位置
    armor.armor_angle_points = {
      cv::Point2d(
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

    // 推理装甲板数字
    const std::array<cv::Point2d, 4> dst_points =
      {cv::Point2d(0.0, 0.0),
       cv::Point2d(32.0, 0.0),
       cv::Point2d(0.0, 32.0),
       cv::Point2d(32.0, 32.0)};
    const cv::Mat rot = cv::getPerspectiveTransform(armor.armor_angle_points, dst_points);
    cv::Mat number_roi;
    cv::warpPerspective((*channel_imgs_)[1], number_roi, rot, (*channel_imgs_)[1].size());

    const std::tuple<std::string, double> classify_output =
      num_classifier_->classify(number_roi);

    armor.armor_label = std::get<0>(classify_output);

    if ("No" == armor.armor_label) continue;
    armor.label_confidence = std::get<1>(classify_output);

    // 存入装甲板
    armors->emplace_back(armor);
    // 画图Debug
    if (UNLIKELY(true == debug_))
    {
      cv::line(
        *debug_img_, armor.lightbar_angle_points[0], armor.lightbar_angle_points[1],
        cv::Scalar(255, 0, 0), 2);
      cv::line(
        *debug_img_, armor.lightbar_angle_points[1], armor.lightbar_angle_points[2],
        cv::Scalar(255, 0, 0), 2);
      cv::line(
        *debug_img_, armor.lightbar_angle_points[2], armor.lightbar_angle_points[3],
        cv::Scalar(255, 0, 0), 2);
      cv::line(
        *debug_img_, armor.lightbar_angle_points[3], armor.lightbar_angle_points[0],
        cv::Scalar(255, 0, 0), 2);
      cv::circle(*debug_img_, armor.lightbar_angle_points[0], 2, cv::Scalar(0, 0, 255), 2);
      cv::circle(*debug_img_, armor.lightbar_angle_points[1], 5, cv::Scalar(0, 0, 255), 2);
      cv::circle(*debug_img_, armor.lightbar_angle_points[2], 8, cv::Scalar(0, 0, 255), 2);
      cv::circle(*debug_img_, armor.lightbar_angle_points[3], 11, cv::Scalar(0, 0, 255), 2);
      cv::drawFrameAxes(
        *debug_img_, camera_info_.camera_matrix, camera_info_.dist_coeffs, armor.r_vec, armor.t_vec,
        50);
      cv::putText(
        *debug_img_, "Label: " + armor.armor_label, armor.center_2d, cv::FONT_HERSHEY_COMPLEX,
        1.0, cv::Scalar(255, 0, 255));
      cv::putText(
        *debug_img_, "Confidence: " + std::to_string(static_cast<int>(armor.label_confidence)),
        armor.center_2d + cv::Point2d(0, 30), cv::FONT_HERSHEY_COMPLEX, 1.0,
        cv::Scalar(255, 0, 255));
    }
  }

  return Status::OK;
}
}  // namespace rm
