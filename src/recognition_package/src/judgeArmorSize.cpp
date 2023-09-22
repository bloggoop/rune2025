/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 21:28:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-23 00:17:22
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/judgeArmorSize.cpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
    ArmorSize RecognitionNode::judgeArmorSize(const std::array<cv::Point2f, 4> &angle_points) const
    {
        double width1  = square((angle_points[0].x - angle_points[1].x)) + square((angle_points[0].y - angle_points[1].y));
        double height1 = square((angle_points[1].x - angle_points[2].x)) + square((angle_points[1].y - angle_points[2].y));
        double width2  = square((angle_points[3].x - angle_points[2].x)) + square((angle_points[3].y - angle_points[2].y));
        double height2 = square((angle_points[0].x - angle_points[3].x)) + square((angle_points[0].y - angle_points[3].y));
        double w_h_ratio = cv::max(width1, width2) / cv::min(height1, height2);

        return square(1.5 * 2) < w_h_ratio ? ArmorSize::SMALL : ArmorSize::BIG;
    }
}  // namespace rm
