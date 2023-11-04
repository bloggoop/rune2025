/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-30 14:29:50
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-10-26 22:28:55
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/SolvePose.cpp
 * @Description: Solve target pose
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/SolvePose.hpp"

namespace rm
{
SolvePose::SolvePose(const cv::Mat & _camera_matrix, const std::vector<double> & _distortion_coeff)
: camera_matrix(_camera_matrix), dist_coeffs(_distortion_coeff)
{
}

SolvePose::SolvePose(
  const std::array<double, 9> & _camera_matrix, const std::vector<double> & _distortion_coeff)
: camera_matrix(cv::Mat(_camera_matrix)), dist_coeffs(_distortion_coeff)
{
}

SolvePose::~SolvePose() {}

void SolvePose::update(const cv::Mat & _camera_matrix, const std::vector<double> & _dist_coeffs)
{
  camera_matrix = _camera_matrix;
  dist_coeffs = _dist_coeffs;
}

void SolvePose::update(
  const std::array<double, 9> & _camera_matrix, const std::vector<double> & _dist_coeffs)
{
  camera_matrix = cv::Mat(_camera_matrix);
  dist_coeffs = _dist_coeffs;
}

bool SolvePose::solvePnP(
  const std::array<cv::Point3f, 4> & object_points, const std::array<cv::Point2f, 4> & image_points,
  cv::Mat * rotation_vector, cv::Mat * translation_vector)
{
  // 检查输入
  if (UNLIKELY(nullptr == rotation_vector || nullptr == translation_vector))
  {
    return false;
  }

  // 解算目标位姿
  // clang-format off
  if (UNLIKELY(false == cv::solvePnP(
      	object_points,
				image_points,
				camera_matrix,
				dist_coeffs,
				*rotation_vector,
      	*translation_vector,
				false,
				cv::SOLVEPNP_IPPE)))
  {
    rotation_vector = nullptr;
    translation_vector = nullptr;
    return false;
  }

  return true;
  // clang-format on
}
}  // namespace rm
