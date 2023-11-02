/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 14:20:58
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-01 16:42:55
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/preProcess.cpp
 * @Description: Image pretreatment.
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/recognition_node.hpp"
namespace rm
{
RecognitionNode::Status RecognitionNode::preProcess(
  const std::shared_ptr<cv::Mat> & src_img, const std::shared_ptr<cv::Mat> & dst_img)
{
  // 检查输入
  if (UNLIKELY(nullptr == dst_img))
  {
    RCLCPP_ERROR(this->get_logger(), "Input a null point to dst_img");
    return Status::ERROR;
  }
  if (UNLIKELY(true == src_img->empty()))
  {
    RCLCPP_WARN(this->get_logger(), "The src_img is empty");
    return Status::ERROR;
  }

  // 预处理
  try
  {
    cv::split(*src_img, *channel_imgs_);
    cv::cvtColor(*src_img, *gray_img_, cv::COLOR_BGR2GRAY);
    cv::threshold(*gray_img_, *dst_img, params_.binarization_threshold_min, 255, cv::THRESH_BINARY);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Pretreat failed: %s", e.what());
    return Status::ERROR;
  }

  return Status::OK;
}
}  // namespace rm
