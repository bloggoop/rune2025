/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2023-11-25 00:50:40
* @LastEditors: Vergissmeinnicht zjz0@outlook.com
* @LastEditTime: 2023-11-30 23:00:00
* @FilePath: src/recognition_package/include/OpenvinoEngine/OpenvinoEngine.hpp
* @Description: OpenVINO Engine.
*
* Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
*/

#ifndef OPENVINO_ENGINE__OPENVINO_ENGINE_HPP_
#define OPENVINO_ENGINE__OPENVINO_ENGINE_HPP_

#include <utility>

#include "openvino/openvino.hpp"
#include "utility"
#include "opencv2/opencv.hpp"

namespace IAE
{
class OpenvinoEngine
{
private:
  std::shared_ptr<ov::Core> core_ = std::make_shared<ov::Core>();
  std::shared_ptr<ov::Model> model_{nullptr};
  std::shared_ptr<ov::preprocess::PrePostProcessor> pre_post_processor{nullptr};
  std::shared_ptr<ov::CompiledModel> compiled_model_{nullptr};
  std::shared_ptr<ov::InferRequest> infer_request_{nullptr};
  size_t types_count_ = 0;
  const ov::Layout input_layout_{"NCHW"};
  const ov::Layout model_tensor_layout_{"NCHW"};
  const std::vector<std::string> label_list_{};
  const ov::element::Type input_type_{};
  const ov::Shape input_shape_{};
  const std::string infer_device_{};

  void preProcess(std::shared_ptr<ov::Model>& model)
  {
    pre_post_processor = std::make_shared<ov::preprocess::PrePostProcessor>(model);
    pre_post_processor->input()
      .tensor()
      .set_shape(input_shape_)
      .set_element_type(input_type_)
      .set_layout(input_layout_);
    pre_post_processor->input().preprocess().resize(ov::preprocess::ResizeAlgorithm::RESIZE_LINEAR);
    pre_post_processor->input().preprocess().scale(255);
    pre_post_processor->input().model().set_layout(model_tensor_layout_);
    pre_post_processor->output().tensor().set_element_type(input_type_);

    model = pre_post_processor->build();

    compiled_model_ = std::make_shared<ov::CompiledModel>(core_->compile_model(model, infer_device_));
    infer_request_ = std::make_shared<ov::InferRequest>(compiled_model_->create_infer_request());
  }

  std::vector<double> postProcess(ov::Tensor& output_tensor, size_t types_count)
  {
#define TENSOR_TOP_RESULT(elem_type)                                              \
  case ov::element::Type_t::elem_type:                                            \
  {                                                                               \
    using tensor_type = ov::fundamental_type_for<ov::element::Type_t::elem_type>; \
    auto output_buffer = output_tensor.data<tensor_type>();                       \
    softmax(output_buffer, types_count);                                          \
    return std::vector<double>(output_buffer, output_buffer + types_count);       \
    break;                                                                        \
  }

    switch (output_tensor.get_element_type())
    {
      TENSOR_TOP_RESULT(f32)
      TENSOR_TOP_RESULT(f64)
      TENSOR_TOP_RESULT(f16)
      TENSOR_TOP_RESULT(i16)
      TENSOR_TOP_RESULT(u8)
      TENSOR_TOP_RESULT(i8)
      TENSOR_TOP_RESULT(u16)
      TENSOR_TOP_RESULT(i32)
      TENSOR_TOP_RESULT(u32)
      TENSOR_TOP_RESULT(i64)
      TENSOR_TOP_RESULT(u64)
      default:
        OPENVINO_ASSERT(
          false, "cannot locate tensor with element type: ", output_tensor.get_element_type());
    }

#undef TENSOR_TOP_RESULT
  }

  template<typename T>
  constexpr inline void softmax(T* buffer, size_t types_count)
  {
    if (nullptr == buffer) throw std::runtime_error("Input pointer is null.");
    // 计算 softmax 以获得概率分布
    T exp_sum = 0.0;
    for (size_t i = 0; i < types_count; ++i)
    {
      buffer[i] = std::exp(buffer[i]);
      exp_sum += buffer[i];
    }
    for (size_t i = 0; i < types_count; ++i)
    {
      buffer[i] /= exp_sum;
    }
  }

public:
  explicit OpenvinoEngine(
    const ov::Model & model,
    const ov::element::Type & input_type,
    const ov::Shape & input_shape,
    std::string  infer_device,
    const std::vector<std::string> & label_list)
  : model_(model.clone()),
    label_list_(label_list),
    input_type_(input_type),
    input_shape_(input_shape),
    infer_device_(std::move(infer_device))
  {
    types_count_ = label_list_.size();
    preProcess(model_);
  }
  explicit OpenvinoEngine(
    const std::string & model_path,
    const ov::element::Type & input_type,
    const ov::Shape & input_shape,
    std::string  infer_device,
    const std::vector<std::string> & label_list)
  : label_list_(label_list),
    input_type_(input_type),
    input_shape_(input_shape),
    infer_device_(std::move(infer_device))
  {
    try
    {
      model_ = core_->read_model(model_path);
    }
    catch (const std::exception & e)
    {
      throw std::runtime_error(std::string("Read model fail: ") + e.what());
    }
    std::clog << "[INFO] Read model: " << model_path << std::endl;
    types_count_ = label_list_.size();
    preProcess(model_);
  }

  std::tuple<std::string, double> infer(const cv::Mat& src)
  {
    // Return 4-dimensional Mat with NCHW dimensions order.
    const cv::Mat blob = cv::dnn::blobFromImage(src, 1.0, src.size(), cv::Scalar(0), false, false);

    infer_request_->set_input_tensor(ov::Tensor(input_type_, input_shape_, blob.data));

    infer_request_->infer();

    ov::Tensor output_tensor = infer_request_->get_output_tensor();
    const auto output_buffer = postProcess(output_tensor, types_count_);

    size_t predict_id = std::distance(
      output_buffer.begin(), std::max_element(output_buffer.begin(), output_buffer.end()));

    return {label_list_[predict_id], output_buffer[predict_id]};
  }
};
} // IAE

#endif  //OPENVINO_ENGINE__OPENVINO_ENGINE_HPP_
