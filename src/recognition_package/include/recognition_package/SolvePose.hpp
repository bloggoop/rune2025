/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-29 20:28:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-10-26 21:33:26
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/include/recognition_package/SolvePose.hpp
 * @Description: Solve target pose.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */
#ifndef RECOGNITION_PACKAGE__SOLVEPOSE_HPP_
#define RECOGNITION_PACKAGE__SOLVEPOSE_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

#include <opencv2/opencv.hpp>
#include <vector>

namespace rm
{
class SolvePose
{
private:
  cv::Mat camera_matrix = cv::Mat::ones(3, 3, CV_64FC1);
  std::vector<double> dist_coeffs{};

public:
  SolvePose() = default;
  SolvePose(const cv::Mat & _camera_matrix, const std::vector<double> & _dist_coeffs);
  SolvePose(const std::array<double, 9> & _camera_matrix, const std::vector<double> & _dist_coeffs);
  void update(const cv::Mat & _camera_matrix, const std::vector<double> & _dist_coeffs);
  void update(
    const std::array<double, 9> & _camera_matrix, const std::vector<double> & _dist_coeffs);
  ~SolvePose();

  bool solvePnP(
    const std::array<cv::Point3f, 4> & object_points,
    const std::array<cv::Point2f, 4> & image_points, cv::Mat * rotation_vector,
    cv::Mat * translation_vector);
};
}  // namespace rm
#endif  // RECOGNITION_PACKAGE__SOLVEPOSE_HPP_
