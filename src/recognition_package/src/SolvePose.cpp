/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-30 14:29:50
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/src/SolvePose.cpp
 * @Description: Solve target pose.
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#include "recognition_package/SolvePose.hpp"

namespace rm
{
SolvePose::SolvePose(
  const cv::Mat & camera_matrix, const std::vector<double> & dist_coeffs)
: camera_matrix_(camera_matrix), dist_coeffs_(dist_coeffs) {}

SolvePose::SolvePose(
  const std::array<double, 9> & camera_matrix, const std::vector<double> & dist_coeffs)
: camera_matrix_(cv::Mat(camera_matrix)), dist_coeffs_(dist_coeffs) {}

void SolvePose::update(const cv::Mat & _camera_matrix, const std::vector<double> & _dist_coeffs)
{
  camera_matrix_ = _camera_matrix;
  dist_coeffs_   = _dist_coeffs;
}

void
SolvePose::solvePnP(
  const std::array<cv::Point3f, 4> & object_points, const std::array<cv::Point2f, 4> & image_points,
  cv::Mat & rotation_vector, cv::Mat & translation_vector)
{
  // 检查输入
  if (UNLIKELY(object_points.empty() || image_points.empty()))
  {
    throw std::runtime_error("object_points or image_points is empty.");
  }

  // 解算目标位姿
  // clang-format off
  if (UNLIKELY(false == cv::solvePnP(
      	object_points,
        image_points,
	      camera_matrix_,
        dist_coeffs_,
        rotation_vector,
      	translation_vector,
	      false,
	      cv::SOLVEPNP_IPPE)))
  {
    throw std::runtime_error("cv::solvePnP error.");
  }
  // clang-format on
}

void
SolvePose::solvePnP(
    const std::array<cv::Point3f, 4> & object_points,
    const std::array<cv::Point2f, 4> & image_points,
    std::vector<cv::Mat> & rotation_vectors,
    std::vector<cv::Mat> & translation_vectors,
    std::vector<double>& reproj_errors)
    {
      // 检查输入
    if (UNLIKELY(object_points.empty() || image_points.empty()))
    {
      throw std::runtime_error("object_points or image_points is empty.");
    }

    // 解算目标位姿
    // clang-format off
    if (UNLIKELY(false == cv::solvePnPGeneric(
          object_points,
          image_points,
          camera_matrix_,
          dist_coeffs_,
          rotation_vectors,
          translation_vectors,
          false,
          cv::SOLVEPNP_IPPE,
          cv::Vec3d(0, 0, 0),
          cv::Vec3d(0, 0, 0),
          reproj_errors)))
    {
      throw std::runtime_error("cv::solvePnP error.");
    }
  // clang-format on
    }
}  // namespace rm
