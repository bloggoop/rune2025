/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 21:28:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/src/judgeArmorSize.cpp
 * @Description: Judge armor plate size type. (Small or Big)
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
RecognitionNode::ArmorSize
RecognitionNode::judgeArmorSize(
  const std::array<cv::Point2f, 4> & angle_points) const
{
  // 计算装甲板的宽高比
  const double width1    = square((angle_points[0].x - angle_points[1].x)) +
                           square((angle_points[0].y - angle_points[1].y));
  const double height1   = square((angle_points[1].x - angle_points[2].x)) +
                           square((angle_points[1].y - angle_points[2].y));
  const double width2    = square((angle_points[3].x - angle_points[2].x)) +
                           square((angle_points[3].y - angle_points[2].y));
  const double height2   = square((angle_points[0].x - angle_points[3].x)) +
                           square((angle_points[0].y - angle_points[3].y));
  const double w_h_ratio = cv::max(width1, width2) / cv::min(height1, height2);
  // 通过宽高比判断装甲板尺寸种类
  return (square(1.5 * 2) < w_h_ratio) ? ArmorSize::BIG : ArmorSize::SMALL;
}
}  // namespace rm
