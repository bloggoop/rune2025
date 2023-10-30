/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 14:36:54
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-10-29 20:55:35
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/findLightbar.cpp
 * @Description: Find Lightbar.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
Status RecognitionNode::findLightbar(const cv::Mat & binary_img, std::vector<LightBar> * lightbars)
{
  // 检查输入
  if (UNLIKELY(nullptr == lightbars))
  {
    RCLCPP_ERROR(this->get_logger(), "Input a null point to lightbars");
    return Status::ERROR;
  }
  if (UNLIKELY(true == binary_img.empty()))
  {
    RCLCPP_ERROR(this->get_logger(), "Input binary_img is empty");
    return Status::ERROR;
  }

  // 加载灯条检测参数
  // LightbarDetect & lightbar_params = autoaim_params_.lightbar_detect;

  // 查找轮廓
  std::vector<std::vector<cv::Point>> light_contours{};
  cv::findContours(
    binary_img, light_contours, cv::RETR_EXTERNAL,
    cv::CHAIN_APPROX_NONE);  // find lightbar contours

  for (const auto & light_contour : light_contours)
  {
    // 轮廓点数量小于等于5时无法进行椭圆拟合
    if (5 >= light_contour.size())
    {
      continue;
    }

    // 面积
    const double contour_area = cv::contourArea(light_contour);
    const double contour_area_min = this->get_parameter("contour_area_min").as_double();
    const double contour_area_max = this->get_parameter("contour_area_max").as_double();
    if (false == (contour_area_min < contour_area && contour_area < contour_area_max))
    {
      continue;
    }

    // 使用最小外接矩形拟合和椭圆拟合构建旋转矩形，综合二者优点
    const cv::RotatedRect light_rect_minArea = cv::minAreaRect(light_contour);
    const cv::RotatedRect light_rect_ellipse = cv::fitEllipse(light_contour);
    cv::RotatedRect light_rect(
      light_rect_minArea.center, light_rect_minArea.size, light_rect_ellipse.angle);

    // 灯条拟合度？
    const double contour_fit_degree = contour_area / light_rect.size.area();
    const double contour_fit_degree_min = this->get_parameter("contour_fit_degree_min").as_double();
    if (contour_fit_degree < contour_fit_degree_min * (1 - 0.3 * (enemy_color_ == LightColor::RED)))
    {
      continue;
    }
    // if (
    //   contour_area / light_rect.size.area() <
    //   lightbar_params.CONTOUR_FIT_DEGREE_MIN * (1 - 0.3 * (enemy_color_ == LightColor::RED)))
    // {
    //   continue;
    // }

    // 角度
    // if (140.0 > light_rect.angle && 40.0 < light_rect.angle)
    // {
    //   continue;
    // }
    // TODO: 我觉得不应该有这种限制，不是正常的装甲板也应该识别
    if (40.0 < light_rect.angle && light_rect.angle < 140.0)
    {
      continue;
    }

    // 修正角度
    if (90.0 < light_rect.angle)
    {
      light_rect.angle -= 180.0;
    }

    // 计算灯条拟合矩形的长宽比
    cv::Point2f light_rect_minArea_points[4];
    light_rect_minArea.points(light_rect_minArea_points);
    const double dist01 = dist2D(light_rect_minArea_points[0], light_rect_minArea_points[1]);
    const double dist12 = dist2D(light_rect_minArea_points[1], light_rect_minArea_points[2]);
    // 由于OpenCV旋转矩形缺陷，重新构造旋转矩形
    cv::RotatedRect light_rect_rebuild;
    if (dist01 > dist12)
    {
      light_rect_rebuild = cv::RotatedRect(light_rect.center, light_rect.size, light_rect.angle);
    }
    else
    {
      light_rect.angle += 90.0;
      cv::Point2f light_rect_points[4];
      light_rect.points(light_rect_points);
      light_rect_rebuild =
        cv::RotatedRect(light_rect_points[0], light_rect_points[1], light_rect_points[2]);
    }

    // 修正长宽比参数
    const double lightbar_length_min = this->get_parameter("lightbar_length_min").as_double();
    const double contour_h_w_ratio_min = this->get_parameter("contour_h_w_ratio_min").as_double();
    const double contour_h_w_ratio_max = this->get_parameter("contour_h_w_ratio_max").as_double();
    double h_w_ratio_min_long = 0.0;
    if (light_rect_rebuild.size.height < lightbar_length_min)
    {
      h_w_ratio_min_long =
        contour_h_w_ratio_min - 0.075 * (lightbar_length_min - light_rect.size.height);
    }
    else
    {
      h_w_ratio_min_long = contour_h_w_ratio_min;
    }
    // 长宽比
    const double h_w_ratio = light_rect_rebuild.size.height / light_rect_rebuild.size.width;
    if (false == (h_w_ratio_min_long < h_w_ratio && h_w_ratio < contour_h_w_ratio_max))
    {
      continue;
    }
    // if (h_w_ratio < h_w_ratio_min_long || h_w_ratio > contour_h_w_ratio_max)
    // {
    //   continue;
    // }

    // 颜色筛选，目前简单筛去己方灯条
    if (enemy_color_ != judgeColor(channel_imgs_, light_rect_rebuild))
    {
      continue;
    }

    // 存入重构后的灯条旋转矩形
    lightbars->emplace_back(light_rect_rebuild);
  }
  // 按从左到右排序，方便下一步进行匹配装甲板
  std::ranges::sort(
    *lightbars,
    [](const LightBar & left, const LightBar & right) { return left.center.x < right.center.x; });

  // Debug 绘制灯条
  // 150 167 60 (lzx的颜色)
  for (auto & lighbar : *lightbars)
  {
    cv::Point2f lightbar_points[4];
    lighbar.points(lightbar_points);
    for (int i = 0; i < 4; ++i)
    {
      cv::line(
        debug_img_, lightbar_points[i], lightbar_points[(i + 1) % 4], cv::Scalar(150, 167, 60), 2);
    }
  }

  return rm::Status::OK;
}
}  // namespace rm
