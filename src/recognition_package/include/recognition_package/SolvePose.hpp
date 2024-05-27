/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-29 20:28:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/include/recognition_package/SolvePose.hpp
 * @Description: Solve target pose.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */
#ifndef RECOGNITION_PACKAGE__SOLVE_POSE_HPP_
#define RECOGNITION_PACKAGE__SOLVE_POSE_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

#include <opencv2/opencv.hpp>
#include <vector>

namespace rm
{
class SolvePose
{
private:
  cv::Mat             camera_matrix_ = cv::Mat::ones(3, 3, CV_64FC1);
  std::vector<double> dist_coeffs_     {};

public:
  SolvePose() = default;
  ~SolvePose() = default;

  SolvePose(const cv::Mat & camera_matrix, const std::vector<double> & dist_coeffs);
  SolvePose(const std::array<double, 9> & camera_matrix, const std::vector<double> & dist_coeffs);

  void update(const cv::Mat & camera_matrix, const std::vector<double> & dist_coeffs);

  void solvePnP(
    const std::array<cv::Point3f, 4> & object_points,
    const std::array<cv::Point2f, 4> & image_points,
    cv::Mat & rotation_vector,
    cv::Mat & translation_vector);

  void solvePnP(
    const std::array<cv::Point3f, 4> & object_points,
    const std::array<cv::Point2f, 4> & image_points,
    std::vector<cv::Mat> & rotation_vectors,
    std::vector<cv::Mat> & translation_vectors,
    std::vector<double>& reproj_errors);
};
}  // namespace rm
#endif  // RECOGNITION_PACKAGE__SOLVE_POSE_HPP_
