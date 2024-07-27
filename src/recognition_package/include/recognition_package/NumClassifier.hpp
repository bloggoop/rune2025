/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-09-01 00:50:40
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/include/recognition_package/NumClassifier.hpp
 * @Description: Number classifier.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef RECOGNITION_PACKAGE__NUM_CLASSIFIER_HPP_
#define RECOGNITION_PACKAGE__NUM_CLASSIFIER_HPP_

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "OpenvinoEngine/OpenvinoEngine.hpp"

namespace rm
{
class NumClassifier
{
private:
  std::string iae_01_model_path_   = "models/01/01.onnx";
  std::string iae_cla8_model_path_ = "models/cla/cla.onnx";
  std::string iae_all_model_path_  = "models/all/all.onnx";
  std::shared_ptr<IAE::OpenvinoEngine> iae_01_;
  std::shared_ptr<IAE::OpenvinoEngine> iae_cla8_;
  std::shared_ptr<IAE::OpenvinoEngine> iae_all_;
  double classifier_threshold_ = 0.6;

public:
  // clang-format off
  NumClassifier(std::string  iae_01_model_path, std::string  iae_cla8_model_path, std::string iae_all_model_path);
  ~NumClassifier() = default;

  double & classifier_threshold() { return classifier_threshold_; }

  std::tuple<std::string, double> classify(cv::Mat & src);
};
}  // namespace rm

#endif  // RECOGNITION_PACKAGE__NUM_CLASSIFIER_HPP_
