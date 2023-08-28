/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-25 16:10:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-08-28 19:20:22
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/recognition/recognition.cpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Vergissmeinnicht, All Rights Reserved. 
 */
#include "recognition_package/recognition.hpp"

namespace rm
{
    Recognition::Recognition(/* args */)
    {

    }
    
    Recognition::~Recognition()
    {
        
    }

    int Recognition::detect(const cv::Mat &src_img, std::vector<Armor> &armors)
    {
        if (rm::Status::OK != pretreat(src_img, binary_img))
        {
            return rm::Status::ERROR;
        }
        std::vector<LightBar> lightbars = {};
        if (rm::Status::OK != findLightbar(binary_img, lightbars))
        {
            return rm::Status::ERROR;
        }
        std::vector<LightBarCouple> lightbar_couples = {};
        if (rm::Status::OK != matchLightbarCouple(lightbars, lightbar_couples))
        {
            return rm::Status::ERROR;
        }

        return rm::Status::OK;
    }




}