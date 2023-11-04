//
// Created by ZJZ0 on 2023/10/24.
//

#include "recognition_package/OpenvinoEngine.hpp"

namespace IAE
{
OpenvinoEngine::OpenvinoEngine(
  const ov::Model & model, const ov::element::Type & input_type, const ov::Shape & input_shape,
  size_t types_count, const std::string & infer_device, const std::vector<std::string> & label_list)
: model_(model.clone()),
  types_count_(types_count),
  label_list_(label_list),
  input_type_(input_type),
  input_shape_(input_shape),
  infer_device_(infer_device)
{
  preProcess(model_);
}

OpenvinoEngine::OpenvinoEngine(
  const std::string & model_path, const ov::element::Type & input_type,
  const ov::Shape & input_shape, size_t types_count, const std::string & infer_device,
  const std::vector<std::string> & label_list)
: types_count_(types_count),
  label_list_(label_list),
  input_type_(input_type),
  input_shape_(input_shape),
  infer_device_(infer_device)
{
  try
  {
    model_ = core_->read_model(model_path);
    std::clog << model_path << std::endl;
    preProcess(model_);
  }
  catch (const std::exception & e)
  {
    std::cerr << "Read models fail: " << e.what() << std::endl;
  }
}

int OpenvinoEngine::preProcess(std::shared_ptr<ov::Model> & model)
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
  return 1;
}

std::vector<double> OpenvinoEngine::postProcess(ov::Tensor & output_tensor, size_t types_count)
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
    TENSOR_TOP_RESULT(f32);
    TENSOR_TOP_RESULT(f64);
    TENSOR_TOP_RESULT(f16);
    TENSOR_TOP_RESULT(i16);
    TENSOR_TOP_RESULT(u8);
    TENSOR_TOP_RESULT(i8);
    TENSOR_TOP_RESULT(u16);
    TENSOR_TOP_RESULT(i32);
    TENSOR_TOP_RESULT(u32);
    TENSOR_TOP_RESULT(i64);
    TENSOR_TOP_RESULT(u64);
    default:
      OPENVINO_ASSERT(
        false, "cannot locate tensor with element type: ", output_tensor.get_element_type());
  }

#undef TENSOR_TOP_RESULT
}

template <typename T>
inline int OpenvinoEngine::softmax(T * buffer, size_t types_count)
{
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

  return 1;
}

int OpenvinoEngine::infer(const cv::Mat & src, IAE::OpenvinoEngine::InferOut & infer_out)
{
  // Return 4-dimensional Mat with NCHW dimensions order.
  const cv::Mat blob = cv::dnn::blobFromImage(src, 1.0, src.size(), cv::Scalar(0), false, false);

  infer_request_->set_input_tensor(ov::Tensor(input_type_, input_shape_, blob.data));

  infer_request_->infer();

  ov::Tensor output_tensor = infer_request_->get_output_tensor();
  const auto output_buffer = postProcess(output_tensor, types_count_);

  size_t predict_id = std::distance(
    output_buffer.begin(), std::max_element(output_buffer.begin(), output_buffer.end()));
  infer_out = InferOut{label_list_[predict_id], output_buffer[predict_id]};

  return 1;
}
}  // namespace IAE
