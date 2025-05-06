/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 14:36:54
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/src/findLightbar.cpp
 * @Description: Find Lightbar.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
void
RecognitionNode::findLightbar(
  const cv::Mat                    & binary_img,
  const std::unique_ptr<LightBars> & lightbars)
{
  // 检查输入
  if (UNLIKELY(true == binary_img.empty()))
  {
    throw std::runtime_error("Input binary_img is empty");
  }

  // 查找轮廓
  std::vector<std::vector<cv::Point>> light_contours{};

  // find lightbar contours
  debug_expense_.findContours = compute_expense([&](){
    cv::findContours(
      binary_img,
      light_contours,
      cv::RETR_EXTERNAL,
      params_.find_contours_mode);
  });

  for (const auto & light_contour : light_contours)
  {
    // 轮廓点数量小于等于5时无法进行椭圆拟合
    if (5 >= light_contour.size()) continue;

    // 面积
    const double contour_area = cv::contourArea(light_contour);
    const bool area_in_range =
      params_.contour_area_min < contour_area && contour_area < params_.contour_area_max;
    if (!area_in_range)
    {
      if (UNLIKELY(debug_params_.lightbar_area && debug_))
      {
        debug_expense_.debug += compute_expense([&](){
          drawContoursParameter(
            *debug_img_,
            light_contour,
            cv::Scalar(144, 238, 144),
            light_contour[0],
            "area: ",
            contour_area,
            cv::Scalar(255, 255, 255));
        });
      }
      continue;
    }

    // 使用最小外接矩形拟合和椭圆拟合构建旋转矩形，综合二者优点
    const cv::RotatedRect light_rect_minArea = cv::minAreaRect(light_contour);
    const cv::RotatedRect light_rect_ellipse = cv::fitEllipse(light_contour);
    cv::RotatedRect light_rect(
      light_rect_minArea.center,
      light_rect_minArea.size,
      light_rect_ellipse.angle);

    // 灯条拟合度
    const double contour_fit_degree = contour_area / light_rect.size.area();
    const bool fit_degree_in_range =
      contour_fit_degree > params_.contour_fit_degree_min;
    if (!fit_degree_in_range)
    {
      if (UNLIKELY(debug_params_.lightbar_fit_degree && debug_))
      {
        debug_expense_.debug += compute_expense([&](){
          drawContoursParameter(
            *debug_img_,
            light_contour,
            cv::Scalar(144, 238, 144),
            light_contour[0],
            "fit_degree: ",
            contour_fit_degree,
            cv::Scalar(255, 255, 255));
        });
      }
      continue;
    }

    // 角度
    // TODO: 我觉得不应该有这种限制，倾斜的装甲板也应该识别
    //  const bool angle_in_range = 40.0 > light_rect.angle || 140.0 < light_rect.angle;
    //  if (!angle_in_range)
    //  {
    //    if (UNLIKELY(debug_params_.lightbar_angle && debug_))
    //    {
    //     debug_expense_.debug += compute_expense([&](){
    //       drawContoursParameter(
    //         *debug_img_,
    //         light_contour,
    //         cv::Scalar(144, 238, 144),
    //         light_contour[0],
    //         "angle: ",
    //         light_rect.angle,
    //         cv::Scalar(255, 255, 255));
    //     });
    //    }
    //    continue;
    //  }

    // 修正角度
    if (90.0 < light_rect.angle) light_rect.angle -= 180.0;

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
    // TODO: 重新审查流程，替换此处理
    double h_w_ratio;
    if (light_rect_rebuild.size.height > light_rect_rebuild.size.width)
    {
      h_w_ratio = light_rect_rebuild.size.height / light_rect_rebuild.size.width;
    }
    else
    {
      h_w_ratio = light_rect_rebuild.size.width / light_rect_rebuild.size.height;
    }
    const bool ratio_in_range =
      h_w_ratio_min_revise < h_w_ratio && h_w_ratio < params_.contour_h_w_ratio_max;
    if (!ratio_in_range)
    {
      if (UNLIKELY(debug_params_.lightbar_h_w_ratio && debug_))
      {
        debug_expense_.debug += compute_expense([&](){
          drawContoursParameter(
            *debug_img_,
            light_contour,
            cv::Scalar(144, 238, 144),
            light_contour[0],
            "h_w_ratio: ",
            h_w_ratio,
            cv::Scalar(255, 255, 255));
        });
      }
      continue;
    }

    // 颜色筛选，目前简单筛去己方灯条
    {
      const auto enemy_color_str = this->get_parameter("lightbar_color").as_string();
      if ("Red" == enemy_color_str)
      {
        enemy_color_ = LightColor::RED;
      }
      else if ("Blue" == enemy_color_str)
      {
        enemy_color_ = LightColor::BLUE;
      }
      else
      {
        throw std::out_of_range("Enemy Lightbar Color is not in range!");
      }
      enemy_color_ = ("Red" == enemy_color_str) ? LightColor::RED : LightColor::BLUE;
    }
    const bool is_enemy =
      enemy_color_ == judgeColor(*channel_imgs_, light_rect_rebuild);
    if (!is_enemy)
    {
      if (UNLIKELY(debug_params_.enemy_lightbar && debug_))
      {
        debug_expense_.debug += compute_expense([&](){
          drawContoursParameter(
            *debug_img_,
            light_contour,
            cv::Scalar(144, 238, 144),
            light_contour[0],
            "is_enemy: ",
            1,
            cv::Scalar(255, 255, 255));
        });
      }
      continue;
    }

    // 存入重构后的灯条旋转矩形
    lightbars->emplace_back(light_rect_rebuild);
  }
  // 按从左到右排序，方便下一步进行匹配装甲板
  std::ranges::sort(
    *lightbars,
    [](const LightBar & left, const LightBar & right)
    { return left.center.x < right.center.x; });

  if (UNLIKELY(debug_params_.rec && debug_))
  {
    // Debug 绘制灯条
    debug_expense_.debug += compute_expense([&](){
      for (const auto & lightbar : *lightbars)
      {
        cv::Point2f lightbar_points[4];
        lightbar.points(lightbar_points);
        const cv::Scalar color =
          LightColor::RED == enemy_color_ ? cv::Scalar(255, 0, 0) : cv::Scalar(0, 0, 255);
        cv::line(*debug_img_, lightbar_points[0], lightbar_points[1], color, 2);
        cv::line(*debug_img_, lightbar_points[1], lightbar_points[2], color, 2);
        cv::line(*debug_img_, lightbar_points[2], lightbar_points[3], color, 2);
        cv::line(*debug_img_, lightbar_points[3], lightbar_points[0], color, 2);
      }
    });
  }
}
}  // namespace rm
