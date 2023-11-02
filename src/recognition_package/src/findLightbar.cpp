/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 14:36:54
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-01 23:40:21
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/findLightbar.cpp
 * @Description: Find Lightbar.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
RecognitionNode::Status RecognitionNode::findLightbar(
  const std::shared_ptr<cv::Mat> & binary_img,
  const std::shared_ptr<std::vector<LightBar>> & lightbars)
{
  // 检查输入
  if (UNLIKELY(nullptr == lightbars))
  {
    RCLCPP_ERROR(this->get_logger(), "Input a null point to lightbars");
    return Status::ERROR;
  }
  if (UNLIKELY(true == binary_img->empty()))
  {
    RCLCPP_ERROR(this->get_logger(), "Input binary_img is empty");
    return Status::ERROR;
  }

  // 查找轮廓
  std::vector<std::vector<cv::Point>> light_contours{};
  cv::findContours(
    *binary_img, light_contours, cv::RETR_EXTERNAL,
    cv::CHAIN_APPROX_NONE);  // find lightbar contours

  // lightbars =
  //   light_contours |
  //   std::views::filter(
  //     [&](const std::vector<cv::Point> & light_contour)
  //     {
  //       if (5 >= light_contour.size())  // 轮廓点数量小于等于5时无法进行椭圆拟合
  //       {
  //         return false;
  //       }

  //       // 面积
  //       const double contour_area = cv::contourArea(light_contour);
  //       if (
  //         false ==
  //         (params_.contour_area_min < contour_area && contour_area < params_.contour_area_max))
  //       {
  //         if (UNLIKELY(true == debug_))
  //         {
  //         }
  //         return false;
  //       }
  //       return true;
  //     }) |
  //   std::views::transform(
  //     [&](const std::vector<cv::Point> & light_contour)
  //     {
  //       // 使用最小外接矩形拟合和椭圆拟合构建旋转矩形，综合二者优点
  //       const cv::RotatedRect light_rect_minArea = cv::minAreaRect(light_contour);
  //       const cv::RotatedRect light_rect_ellipse = cv::fitEllipse(light_contour);
  //       cv::RotatedRect light_rect(
  //         light_rect_minArea.center, light_rect_minArea.size, light_rect_ellipse.angle);
  //       // return light_rect;
  //       // return std::tuple<cv::RotatedRect, cv::RotatedRect>(light_rect, light_rect_minArea);
  //     }) |
  //   std::views::filter(
  //     [&](const cv::RotatedRect & light_rect)
  //     {
  //       // 灯条拟合度？
  //       const double contour_fit_degree = contour_area / light_rect.size.area();
  //       if (
  //         contour_fit_degree <
  //         params_.contour_fit_degree_min * (1 - 0.3 * (enemy_color_ == LightColor::RED)))
  //       {
  //         if (UNLIKELY(true == debug_))
  //         {
  //         }
  //         return false;
  //       }

  //       // 角度
  //       // TODO: 我觉得不应该有这种限制，不是正常的装甲板也应该识别
  //       if (40.0 < light_rect.angle && light_rect.angle < 140.0)
  //       {
  //         if (UNLIKELY(true == debug_))
  //         {
  //         }
  //         return false;
  //       }
  //       return true;
  //     }) |
  //   std::views::transform(
  //     [&](cv::RotatedRect & light_rect)
  //     {
  //       // 修正角度
  //       if (90.0 < light_rect.angle)
  //       {
  //         if (UNLIKELY(true == debug_))
  //         {
  //         }
  //         light_rect.angle -= 180.0;
  //       }

  //       // 计算灯条拟合矩形的长宽比
  //       cv::Point2f light_rect_minArea_points[4];
  //       light_rect_minArea.points(light_rect_minArea_points);
  //       const double dist01 = dist2D(light_rect_minArea_points[0], light_rect_minArea_points[1]);
  //       const double dist12 = dist2D(light_rect_minArea_points[1], light_rect_minArea_points[2]);
  //       // 由于OpenCV旋转矩形缺陷，重新构造旋转矩形
  //       cv::RotatedRect light_rect_rebuild;
  //       if (dist01 > dist12)
  //       {
  //         light_rect_rebuild =
  //           cv::RotatedRect(light_rect.center, light_rect.size, light_rect.angle);
  //       }
  //       else
  //       {
  //         light_rect.angle += 90.0;
  //         cv::Point2f light_rect_points[4];
  //         light_rect.points(light_rect_points);
  //         light_rect_rebuild =
  //           cv::RotatedRect(light_rect_points[0], light_rect_points[1], light_rect_points[2]);
  //       }

  //       return light_rect_rebuild;
  //     }) |
  //   std::views::filter(
  //     [&](const cv::RotatedRect & light_rect_rebuild)
  //     {
  //       // 修正长宽比参数
  //       double h_w_ratio_min_revise = params_.contour_h_w_ratio_min;
  //       if (light_rect_rebuild.size.height < params_.lightbar_length_min)
  //       {
  //         // h_w_ratio_min_revise -= 0.075 * (params_.lightbar_length_min - light_rect.size.height);
  //         h_w_ratio_min_revise -= 0.075 * (params_.lightbar_length_min - light_rect.size.height);
  //       }

  //       // 长宽比
  //       double h_w_ratio = light_rect_rebuild.size.height / light_rect_rebuild.size.width;
  //       if (
  //         false == (h_w_ratio_min_revise < h_w_ratio && h_w_ratio < params_.contour_h_w_ratio_max))
  //       {
  //         if (UNLIKELY(true == debug_))
  //         {
  //         }
  //         return false;
  //       }

  //       // 颜色筛选，目前简单筛去己方灯条
  //       if (enemy_color_ != judgeColor(*channel_imgs_, light_rect_rebuild))
  //       {
  //         if (UNLIKELY(true == debug_))
  //         {
  //         }
  //         return false;
  //       }
  //       return true;
  //     });

  for (const auto & light_contour : light_contours)
  {
    // 轮廓点数量小于等于5时无法进行椭圆拟合
    if (5 >= light_contour.size())
    {
      continue;
    }

    // 面积
    const double contour_area = cv::contourArea(light_contour);
    const bool area_in_range =
      params_.contour_area_min < contour_area && contour_area < params_.contour_area_max;
    if (!area_in_range)
    {
      if (UNLIKELY(true == debug_))
      {
      }
      continue;
    }

    // 使用最小外接矩形拟合和椭圆拟合构建旋转矩形，综合二者优点
    const cv::RotatedRect light_rect_minArea = cv::minAreaRect(light_contour);
    const cv::RotatedRect light_rect_ellipse = cv::fitEllipse(light_contour);
    cv::RotatedRect light_rect(
      light_rect_minArea.center, light_rect_minArea.size, light_rect_ellipse.angle);

    // 灯条拟合度？
    const double contour_fit_degree = contour_area / light_rect.size.area();
    const bool fit_degree_in_range =
      contour_fit_degree > params_.contour_fit_degree_min * (1 - 0.3 * (enemy_color_ == LightColor::RED));
    if (!fit_degree_in_range)
    {
      if (UNLIKELY(true == debug_))
      {
      }
      continue;
    }

    // 角度
    // TODO: 我觉得不应该有这种限制，不是正常的装甲板也应该识别
    const bool angle_in_range = 40.0 > light_rect.angle || 140.0 < light_rect.angle;
    if (!angle_in_range)
    {
      if (UNLIKELY(true == debug_))
      {
      }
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
    double h_w_ratio_min_revise = params_.contour_h_w_ratio_min;
    const bool height_in_range =
      light_rect_rebuild.size.height > params_.lightbar_length_min;
    if (!height_in_range)
    {
      h_w_ratio_min_revise -= 0.075 * (params_.lightbar_length_min - light_rect.size.height);
    }

    // 长宽比
    double h_w_ratio = light_rect_rebuild.size.height / light_rect_rebuild.size.width;
    const bool ratio_in_range =
      h_w_ratio_min_revise < h_w_ratio && h_w_ratio < params_.contour_h_w_ratio_max;
    if (!ratio_in_range)
    {
      if (UNLIKELY(true == debug_))
      {
      }
      continue;
    }

    // 颜色筛选，目前简单筛去己方灯条
    const bool is_enemy =
      enemy_color_ == judgeColor(*channel_imgs_, light_rect_rebuild);
    if (!is_enemy)
    {
      if (UNLIKELY(true == debug_))
      {
      }
      continue;
    }

    // 存入重构后的灯条旋转矩形
    lightbars->emplace_back(light_rect_rebuild);
  }
  // 按从左到右排序，方便下一步进行匹配装甲板
  std::ranges::sort(
    *lightbars,
    [](const LightBar & left, const LightBar & right) { return left.center.x < right.center.x; });

  if (UNLIKELY(true == debug_))
  {
    // Debug 绘制灯条
    // 150 167 60 (lzx的颜色)
    for (const auto & lightbar : *lightbars)
    {
      cv::Point2f lightbar_points[4];
      lightbar.points(lightbar_points);
      for (int i = 0; i < 4; ++i)
      {
        cv::line(
          *debug_img_, lightbar_points[i], lightbar_points[(i + 1) % 4], cv::Scalar(150, 167, 60),
          2);
      }
    }
  }

  return Status::OK;
}
}  // namespace rm
