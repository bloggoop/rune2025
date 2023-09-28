/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-30 14:29:50
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-28 20:38:51
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/SolvePose.cpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/SolvePose.hpp"

namespace rm
{
SolvePose::SolvePose(const cv::Mat& _camera_matrix, const std::vector<double> &_distortion_coeff) : camera_matrix(_camera_matrix),
                                                                                                    dist_coeffs(_distortion_coeff) {}

SolvePose::SolvePose(const std::array<double, 9> &_camera_matrix, const std::vector<double> &_distortion_coeff) : camera_matrix(cv::Mat(_camera_matrix)),
                                                                                                                    dist_coeffs(_distortion_coeff) {}

SolvePose::~SolvePose() {}

void SolvePose::update(const cv::Mat& _camera_matrix, const std::vector<double> &_dist_coeffs)
{
    camera_matrix = _camera_matrix;
    dist_coeffs = _dist_coeffs;
}

void SolvePose::update(const std::array<double, 9> &_camera_matrix, const std::vector<double> &_dist_coeffs)
{
    camera_matrix = cv::Mat(_camera_matrix);
    dist_coeffs = _dist_coeffs;
}

bool SolvePose::solvePnP(const std::array<cv::Point3f, 4> &object_points, const std::array<cv::Point2f, 4> &image_points, cv::Mat *rotation_vector, cv::Mat *translation_vector)
{
    if (nullptr == rotation_vector || nullptr == translation_vector) return false;
    // std::clog << "camera_info_.camera_matrix: \n" << camera_matrix << std::endl;
    // std::clog << "camera_info_.dist_coeffs: \n"
    //         << " " << dist_coeffs[0]
    //         << " " << dist_coeffs[1]
    //         << " " << dist_coeffs[2]
    //         << " " << dist_coeffs[3]
    //         << " " << dist_coeffs[4] << std::endl;
    // std::clog << "object point 1: " << object_points[0] << std::endl;
    // std::clog << "object point 2: " << object_points[1] << std::endl;
    // std::clog << "object point 3: " << object_points[2] << std::endl;
    // std::clog << "object point 4: " << object_points[3] << std::endl;

    // std::clog << "image point 1: " << image_points[0] << std::endl;
    // std::clog << "image point 2: " << image_points[1] << std::endl;
    // std::clog << "image point 3: " << image_points[2] << std::endl;
    // std::clog << "image point 4: " << image_points[3] << std::endl;
    if (false == cv::solvePnP(object_points, image_points, camera_matrix, dist_coeffs, *rotation_vector, *translation_vector, false, cv::SOLVEPNP_IPPE))
    {
        rotation_vector = nullptr;
        translation_vector = nullptr;
        return false;
    }
    else
    {
        return true;
    }
}
}  // namespace rm
