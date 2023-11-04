//
// Created by ZJZ0 on 2023/11/3.
//

#include "recognition_package/NumClassifier.hpp"

namespace rm
{
NumClassifier::NumClassifier()
{
  auto pkg_path = ament_index_cpp::get_package_share_directory("recognition_package");

  iae_01_ = std::make_shared<IAE::OpenvinoEngine>(
    IAE::OpenvinoEngine(
      pkg_path + "/models/01.onnx",
      ov::element::f32,
      {1, 1, 32, 32},
      2,
      "CPU",
      std::vector<std::string>{"No", "Yes"}));
    iae_cla8_ = std::make_shared<IAE::OpenvinoEngine>(
      IAE::OpenvinoEngine(
      pkg_path + "/models/cla.onnx",
        ov::element::f32,
        {1, 1, 32, 32},
        8,
        "CPU",
        std::vector<std::string>{"One", "Two", "Three", "Four", "Five", "Outpost", "Sentry", "Base"}));
}

std::tuple<std::string, double> NumClassifier::classify(cv::Mat & src)
{
  cv::resize(src, src, cv::Size(32, 32));

  IAE::OpenvinoEngine::InferOut infer_out{};
  iae_01_->infer(src, infer_out);

  if ("No" == infer_out.label)
  {
    return {infer_out.label, infer_out.confidence};
  }

  iae_cla8_->infer(src, infer_out);
  if (infer_out.confidence < classifier_threshold_)
  {
    return {"No", infer_out.confidence};
  }

  return  {infer_out.label, infer_out.confidence};
}
}
