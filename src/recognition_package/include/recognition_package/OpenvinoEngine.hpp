//
// Created by ZJZ0 on 2023/10/24.
//

#ifndef INFERENCE_ACCELERATION_ENGINE_OPENVINOENGINE_HPP_
#define INFERENCE_ACCELERATION_ENGINE_OPENVINOENGINE_HPP_

#include <opencv4/opencv2/opencv.hpp>
#include "openvino/openvino.hpp"
#include <utility>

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

        int preProcess(std::shared_ptr<ov::Model>& model);

        std::vector<double> postProcess(ov::Tensor& output_tensor, size_t types_count);

        template<typename T>
        inline int softmax(T* buffer, size_t types_count);

    public:
        struct InferOut
        {
            std::string label = "None";
            double confidence = 0.0;
        };
        explicit OpenvinoEngine(const ov::Model& model, const ov::element::Type& input_type, const ov::Shape& input_shape, size_t types_count, const std::string& infer_device, const std::vector<std::string>& label_list);

        explicit OpenvinoEngine(const std::string& model_path, const ov::element::Type& input_type, const ov::Shape& input_shape,  size_t types_count, const std::string& infer_device, const std::vector<std::string>& label_list);

        int infer(const cv::Mat& src, InferOut& infer_out);
    };

} // IAE

#endif //INFERENCE_ACCELERATION_ENGINE_OPENVINOENGINE_HPP_
