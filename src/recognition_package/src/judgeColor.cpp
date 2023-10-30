/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 18:48:09
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-10-31 02:32:14
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/judgeColor.cpp
 * @Description: Judge lightbar color.
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/recognition_node.hpp"

namespace rm
{
RecognitionNode::LightColor RecognitionNode::judgeColor(
  const std::array<cv::Mat, 3> & channel_imgs, const cv::RotatedRect & lightbar)
{
  // 取灯条旋转矩形周围的最小包围矩形作为ROI, 减少计算量
  cv::Rect2f roi = lightbar.boundingRect2f();
  // 限制ROI在图像范围内
  makeRectSafe(&roi, cv::Size(channel_imgs[0].cols, channel_imgs[0].rows));
  // 截取灯条
  const cv::Mat mark = cv::Mat::zeros(channel_imgs[0](roi).size(), CV_8UC1);
  cv::Point2f rRectPoint[4];
  lightbar.points(rRectPoint);
  cv::line(mark, rRectPoint[0] - roi.tl(), rRectPoint[1] - roi.tl(), cv::Scalar(255));
  cv::line(mark, rRectPoint[1] - roi.tl(), rRectPoint[2] - roi.tl(), cv::Scalar(255));
  cv::line(mark, rRectPoint[2] - roi.tl(), rRectPoint[3] - roi.tl(), cv::Scalar(255));
  cv::line(mark, rRectPoint[3] - roi.tl(), rRectPoint[0] - roi.tl(), cv::Scalar(255));
  cv::floodFill(mark, lightbar.center - roi.tl(), 255, nullptr);  // 255像素填充旋转矩形

  // 使用灯条矩形内的红蓝通道像素均值差判断颜色
  const cv::Scalar scalar_red = cv::mean(channel_imgs[2](roi), mark);
  const cv::Scalar scalar_blue = cv::mean(channel_imgs[0](roi), mark);

  return scalar_red[0] > scalar_blue[0] ? LightColor::RED : LightColor::BLUE;
}
}  // namespace rm
