#include <iostream>
#include <vector>
#include <string>
#include <memory>
#include <utility>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include "openvino/openvino.hpp"

#pragma once

namespace rune {
  static constexpr int NUM_CLASS = 1;
  static constexpr int NUM_KEYPOINTS_out = 13;
  static constexpr int NUM_KEYPOINTS_out_3 = NUM_KEYPOINTS_out * 3;
  static constexpr int NUM_KEYPOINTS_target = 9;
  static constexpr int NUM_KEYPOINTS_target_3 = NUM_KEYPOINTS_target * 3;

  // bool debug_OpenVINO_rune = true;

  enum class Color {
    RED,
    BLUE
  };

  struct PosePoints {
    Color class_color;
    cv::Rect box;
    std::vector<cv::Point2f> keypoints;
    float prob;
  };

  class OpenVINO_rune {
  private:
    std::string model_path_;
    std::string red_model_path_;
    std::string blue_model_path_;
    bool isRed_;
    int num_keypoints_;
    cv::Size target_size_;
    float iou_threshlod_;
    Eigen::Matrix<float, 3, 3> transform_matrix_;
    std::chrono::high_resolution_clock::time_point last_stamp_ = std::chrono::high_resolution_clock::now();


    std::shared_ptr<ov::Model> model_;
    std::string infer_device_ = "CPU";
    std::shared_ptr<ov::CompiledModel> compiled_model_;
    std::shared_ptr<ov::InferRequest> infer_request_;
    ov::element::Type element_type_ = ov::element::f32;
    cv::Mat blob_;
    ov::Tensor input_tensor_;
    cv::Mat output_buffer_;

    void letterBox(cv::Mat& img);

    bool generateCandidates(std::vector<PosePoints>& points_info, const cv::Mat& output_buffer, float box_threshlod);

    float calculate_iou(cv::Rect a, cv::Rect b);

    PosePoints nms(std::vector<PosePoints>& points_info);

    void transform_points_letbox_2_realimg(std::vector<cv::Point2f>& points_info);
    void transform_points_letbox_2_realimg(cv::Rect &rect);

  public:
    OpenVINO_rune(std::string red_model_path, std::string blue_model_path, bool isRed, cv::Size target_size, float iou_threshlod);
    OpenVINO_rune(std::string model_path, cv::Size target_size, float iou_threshlod, bool out_or_target);
    ~OpenVINO_rune();

    void preprocess(cv::Mat& img, ov::element::Type type);

    bool infer();

    PosePoints postprocess();

    PosePoints detect(cv::Mat img);

    cv::Mat draw_pose(cv::Mat& img, PosePoints& points_info);
  };
}
