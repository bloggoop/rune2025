/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-09-01 00:50:40
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-10-06 19:49:56
 * @FilePath:
 * /Sentry_AutoSystem/src/recognition_package/include/recognition_package/NumClassifier.hpp
 * /Sentry_AutoSystem/src/recognition_package/include/recognition_package/NumClassifier.hpp
 * @Description: Number classifier.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef RECOGNITION_PACKAGE__NUMCLASSIFIER_HPP_
#define RECOGNITION_PACKAGE__NUMCLASSIFIER_HPP_

#include <ament_index_cpp/get_package_share_directory.hpp>
#include "recognition_package/OpenvinoEngine.hpp"

namespace rm
{
class NumClassifier
{
private:
  std::shared_ptr<IAE::OpenvinoEngine> iae_01_;
  std::shared_ptr<IAE::OpenvinoEngine> iae_cla8_;
  double classifier_threshold_ = 0.6;

public:
  // clang-format off
  NumClassifier();

  double classifier_threshold() const { return classifier_threshold_; }
  double & classifier_threshold() { return classifier_threshold_; }

  std::tuple<std::string, double> classify(cv::Mat & src);

  ~NumClassifier() = default;
};
}  // namespace rm

#endif  // RECOGNITION_PACKAGE__NUMCLASSIFIER_HPP_
