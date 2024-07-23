/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2023-08-28 21:28:28
* @LastEditors: Vergissmeinnicht zjz0@outlook.com
* @LastEditTime: 2023-11-30 23:00:00
* @FilePath: src/recognition_package/src/NumClassifier.cpp
* @Description: Number Classifier.
*
* Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
*/

#include <utility>

#include "recognition_package/NumClassifier.hpp"

namespace rm
{
NumClassifier::NumClassifier(
  std::string iae_01_model_path,
  std::string iae_cla8_model_path,
  std::string iae_all_model_path)
: iae_01_model_path_(std::move(iae_01_model_path)),
  iae_cla8_model_path_(std::move(iae_cla8_model_path)),
  iae_all_model_path_(std::move(iae_all_model_path))
{
  auto pkg_path = ament_index_cpp::get_package_share_directory("recognition_package");

  iae_01_ = std::make_shared<IAE::OpenvinoEngine>(IAE::OpenvinoEngine(
    pkg_path + "/" + iae_01_model_path_,
    ov::element::f32,
    {1, 1, 32, 32},
    "CPU",
    {"No", "Yes"}));
  iae_cla8_ = std::make_shared<IAE::OpenvinoEngine>(IAE::OpenvinoEngine(
    pkg_path + "/" + iae_cla8_model_path_,
    ov::element::f32,
    {1, 1, 32, 32},
    "CPU",
    {"One", "Two", "Three", "Four", "Five", "Outpost", "Sentry", "Base"}));
  iae_all_ = std::make_shared<IAE::OpenvinoEngine>(IAE::OpenvinoEngine(
    pkg_path + "/" + iae_all_model_path_,
    ov::element::f32,
    {1, 1, 32, 32},
    "CPU",
    {"No", "One", "Two", "Three", "Four", "Five", "Outpost", "Sentry", "Base"}));
}

std::tuple<std::string, double>
NumClassifier::classify(cv::Mat & src)
{
  if (src.empty()) throw std::runtime_error("NumClassifier input is empty.");

  // pre-process
  cv::resize(src, src, cv::Size(32, 32));
  cv::threshold(src, src, 0, 255, cv::THRESH_OTSU);

  // const auto [label_01, confidence_01] = iae_01_->infer(src);
  // if ("No" == label_01) return {label_01, confidence_01};

  // const auto [label_cla8, confidence_cla8] = iae_cla8_->infer(src);
  // if (confidence_cla8 < classifier_threshold_) return {"No", confidence_cla8};

  const auto [label, confidence] = iae_all_->infer(src);
  if (confidence < classifier_threshold_) return {"No", confidence};

  return {label, confidence};
}
}
