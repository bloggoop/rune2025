/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 14:20:58
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-08-28 14:33:49
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/recognition/pretreat.cpp
 * @Description: Image pretreatment.
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/recognition.hpp"

namespace rm
{
    int Recognition::pretreat(const cv::Mat &src_img, cv::Mat &dst_img)
    {
        try
        {
            cv::split(src_img, channel_imgs);
            cv::cvtColor(src_img, gray_img, cv::COLOR_BGR2GRAY);
            cv::threshold(gray_img, binary_img, threshold_min_value, 255, cv::THRESH_BINARY);
            dst_img = binary_img;
        }
        catch (const std::exception &e)
        {
            std::cerr << e.what() << '\n';
            return rm::Status::ERROR;
        }

        return rm::Status::OK;
    }
}