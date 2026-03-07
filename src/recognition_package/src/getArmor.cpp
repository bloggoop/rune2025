/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-29 20:17:40
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/src/getArmor.cpp
 * @Description: Get Armor.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"
#include <numeric>

namespace rm
{
void
RecognitionNode::getArmor(
  const LightBarCouples                  & lightbar_couples,
  const std::unique_ptr<Armors>          & armors)
{
  // 检查输入
  if (UNLIKELY(true == lightbar_couples.empty()))
  {
    throw std::runtime_error("Input lightbar_couples is empty");
  }

  // 遍历灯条对
  for (const auto & lightbar_couple : lightbar_couples)
  {
    Armor armor;
    armor.time_stamp = this->now();
    const LightBar & l = lightbar_couple.left_lightbar;
    const LightBar & r = lightbar_couple.right_lightbar;\
    armor.left_lightbar = l;
    armor.right_lightbar = r;
    // 计算装甲板灯条对的角点在图像上的位置
    armor.lightbar_angle_points = {
      cv::Point2f(
        static_cast<float>(l.center.x - cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height / 2.0),
        static_cast<float>(l.center.y - sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height / 2.0)),
      cv::Point2f(
        static_cast<float>(r.center.x - cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0),
        static_cast<float>(r.center.y - sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0)),
      cv::Point2f(
        static_cast<float>(r.center.x + cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0),
        static_cast<float>(r.center.y + sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height / 2.0)),
      cv::Point2f(
        static_cast<float>(l.center.x + cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height / 2.0),
        static_cast<float>(l.center.y + sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height / 2.0))};
    armor.center_2d =
      (armor.lightbar_angle_points[0] +
       armor.lightbar_angle_points[2] +
       armor.lightbar_angle_points[1] +
       armor.lightbar_angle_points[3]) / 4;
    // 判断装甲板尺寸种类
    armor.armor_size = judgeArmorSize(armor.lightbar_angle_points);
    armor.l_angle = l.angle;
    armor.r_angle = r.angle;
    // 求解装甲板的旋转矩阵和平移矩阵
    const std::array<cv::Point3f, 4> & object_points =
      ArmorSize::SMALL == armor.armor_size ? params_.small_armor_object : params_.big_armor_object;
    
    armor.object_points = object_points;
    solve_->solvePnP(object_points, armor.lightbar_angle_points, armor.r_vec, armor.t_vec);
    solve_->solvePnP(object_points, armor.lightbar_angle_points, armor.r_vecs, armor.t_vecs, armor.reproj_errors);

    // 计算装甲板角点在图像上的位置
    armor.armor_angle_points = {
      cv::Point2f(
        static_cast<float>(l.center.x - cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height),
        static_cast<float>(l.center.y - sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height)),
      cv::Point2f(
        static_cast<float>(r.center.x - cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height),
        static_cast<float>(r.center.y - sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height)),
      cv::Point2f(
        static_cast<float>(r.center.x + cos(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height),
        static_cast<float>(r.center.y + sin(CV_PI * (r.angle + 90.0) / 180.0) * r.size.height)),
      cv::Point2f(
        static_cast<float>(l.center.x + cos(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height),
        static_cast<float>(l.center.y + sin(CV_PI * (l.angle + 90.0) / 180.0) * l.size.height))};

    // 推理装甲板数字
    cv::Mat classifier_input;
    const std::array<cv::Point2f, 4> dst_points{
      cv::Point2f(0.0, 0.0),
      cv::Point2f(32.0, 0.0),
      cv::Point2f(32.0, 32.0),
      cv::Point2f(0.0, 32.0)};

    std::array<cv::Point2f, 4> armor_angle_points;
    if (ArmorSize::SMALL == armor.armor_size)
    {
      armor_angle_points = armor.armor_angle_points;
    }
    else
    {
      armor_angle_points =
        {(armor.armor_angle_points[0] + ((armor.armor_angle_points[0] + armor.armor_angle_points[1]) / 2.0)) / 2.0,
         (armor.armor_angle_points[1] + ((armor.armor_angle_points[0] + armor.armor_angle_points[1]) / 2.0)) / 2.0,
         (armor.armor_angle_points[2] + ((armor.armor_angle_points[2] + armor.armor_angle_points[3]) / 2.0)) / 2.0,
         (armor.armor_angle_points[3] + ((armor.armor_angle_points[2] + armor.armor_angle_points[3]) / 2.0)) / 2.0};
    }
    cv::Mat rot = cv::getPerspectiveTransform(armor_angle_points, dst_points);
    cv::warpPerspective((*channel_imgs_)[1], classifier_input, rot, cv::Size(32, 32));
    // 擦除灯条
    {
      for (int y = 0; y < 32; ++y)
        for (int x = 0; x < 3; ++x)
        {
          classifier_input.at<uchar>(y, x) = 0;
          classifier_input.at<uchar>(y, 31 - x) = 0;
        }
      for (int x = 0; x < 32; ++x)
        for (int y = 0; y < 1; ++y)
        {
          classifier_input.at<uchar>(y, x) = 0;
          classifier_input.at<uchar>(31 - y, x) = 0;
        }
    }

    const auto start = this->now();
    const auto [label, confidence] = num_classifier_->classify(classifier_input);
    const auto end = this->now();
    debug_expense_.classifier = (end - start).to_chrono<std::chrono::microseconds>();

    // Debug
    if (UNLIKELY(debug_params_.classifier_input && debug_))
    {
      debug_expense_.debug += compute_expense([&](){
        std_msgs::msg::Header header;
        header.frame_id = "armor";
        header.stamp = this->now();
        debug_classifier_input_pub_.publish(cv_bridge::CvImage(header, "mono8", classifier_input).toImageMsg());
      });
    }

    if ("No" == label) continue;
    armor.armor_label = label;
    armor.label_confidence = confidence;

    // 存入装甲板
    armors->emplace_back(armor);
    // Debug画图
    if (UNLIKELY(debug_params_.rec && debug_))
    {
      debug_expense_.debug += compute_expense([&](){
        cv::line(
          *debug_img_,
          armor.lightbar_angle_points[0], armor.lightbar_angle_points[1],
          cv::Scalar(0, 255, 0), 3);
        cv::line(
          *debug_img_,
          armor.lightbar_angle_points[1], armor.lightbar_angle_points[2],
          cv::Scalar(0, 255, 0), 3);
        cv::line(
          *debug_img_,
          armor.lightbar_angle_points[2], armor.lightbar_angle_points[3],
          cv::Scalar(0, 255, 0), 3);
        cv::line(
          *debug_img_,
          armor.lightbar_angle_points[3], armor.lightbar_angle_points[0],
          cv::Scalar(0, 255, 0), 3);
        const cv::Scalar color =
          LightColor::RED == enemy_color_ ? cv::Scalar(255, 0, 0) : cv::Scalar(0, 0, 255);
        cv::circle(*debug_img_, armor.lightbar_angle_points[0], 2, color, 2);
        cv::circle(*debug_img_, armor.lightbar_angle_points[1], 2, color, 2);
        cv::circle(*debug_img_, armor.lightbar_angle_points[2], 2, color, 2);
        cv::circle(*debug_img_, armor.lightbar_angle_points[3], 2, color, 2);
        cv::drawFrameAxes(
          *debug_img_,
          camera_info_.camera_matrix, camera_info_.dist_coeffs,
          armor.r_vec, armor.t_vec,
          50, 10);
      });
    }

    if (UNLIKELY(debug_params_.classifier && debug_))
    {
      debug_expense_.debug += compute_expense([&](){
        const std::string size_name = ArmorSize::SMALL == armor.armor_size ? "Small" : "Big";
        cv::putText(
          *debug_img_,
          "AS   : " + size_name,
          armor.center_2d + cv::Point2d(-100, -30 + 80),
          cv::FONT_HERSHEY_TRIPLEX, 1.0, cv::Scalar(255, 0, 255));
        cv::putText(
          *debug_img_,
          "Unit: " + label,
          armor.center_2d + cv::Point2d(-100, 0 + 80),
          cv::FONT_HERSHEY_TRIPLEX, 1.0, cv::Scalar(255, 0, 255));
        cv::putText(
          *debug_img_,
          "CM:   " + std::to_string(confidence),
          armor.center_2d + cv::Point2d(-100, 30 + 80),
          cv::FONT_HERSHEY_TRIPLEX, 1.0, cv::Scalar(255, 0, 255));
      });
    }
  }
}
}  // namespace rm
