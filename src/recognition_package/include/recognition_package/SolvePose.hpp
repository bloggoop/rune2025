/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-29 20:28:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-08-29 23:01:34
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/include/recognition_package/SolvePose.hpp
 * @Description: Solve Object Pose.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */
#ifndef SOLVE_POSE_
#define SOLVE_POSE_
#include <opencv2/opencv.hpp>

namespace rm
{
    class SolvePose
    {
    private:
        cv::Mat camera_matrix = cv::Mat::ones(3, 3, CV_64FC1);
        std::vector<double> dist_coeffs = {};

    public:
        explicit SolvePose(const cv::Mat &_camera_matrix, const cv::Mat &_dist_coeffs);
        explicit SolvePose(const std::array<double, 9> &_camera_matrix, const std::vector<double> &_dist_coeffs);
        ~SolvePose();

        int solvePnP(const std::array<cv::Point3f, 4> &object_points, const std::array<cv::Point2f, 4> &image_points, cv::Mat &t_vec, cv::Mat &r_vec);
    };
} // namespace rm

#endif