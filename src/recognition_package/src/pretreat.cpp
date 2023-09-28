/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 14:20:58
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-28 20:38:28
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/pretreat.cpp
 * @Description: Image pretreatment.
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/recognition_node.hpp"
namespace rm
{
Status RecognitionNode::pretreat(const cv::Mat &src_img, cv::Mat *dst_img)
{
    if (nullptr == dst_img)
    {
        RCLCPP_ERROR(this->get_logger(), "Input a null point to dst_img");
        return rm::Status::ERROR;
    }
    if (true == src_img.empty())
    {
        RCLCPP_WARN(this->get_logger(), "The src_img is empty");
        return rm::Status::ERROR;
    }
    try
    {
        cv::split(src_img, channel_imgs_);
        cv::cvtColor(src_img, gray_img_, cv::COLOR_BGR2GRAY);
        cv::threshold(gray_img_, *dst_img, threshold_min_value_, 255, cv::THRESH_BINARY);
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        return rm::Status::ERROR;
    }

    return rm::Status::OK;
}
}  // namespace rm
