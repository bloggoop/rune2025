#include <iostream>
#include <vector>
#include <string>
#include <memory>
#include <utility>
#include <Eigen/Dense>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include "openvino/openvino.hpp"

#pragma once

namespace rune {
  static constexpr int NUM_CLASS = 1;
  static constexpr int NUM_KEYPOINTS = 4;
  static constexpr int NUM_KEYPOINTS_3 = NUM_KEYPOINTS * 3;

  static constexpr int JUMP_CONFIRM_THRESHOLD = 3;

  // bool debug_OpenVINO_rune = true;

  enum class Color {
    RED,
    BLUE
  };

  struct NetClass {
    static constexpr int TARGET = 0;
    // static constexpr int Activate_FANBLADE = 1;
    // static constexpr int Deactivate_FANBLADE = 2;
  };

  /**
    * @brief 能量机关旋转状态 
    */
  enum class RuneRotationStatue
  {
    CW,   /**< 顺时针*/
    CCW,  /**< 逆时针*/
    NONE
  };

  struct PosePoints {
    int pose_class;
    cv::Rect box;
    std::vector<cv::Point2f> keypoints;
    float prob;
  };

  struct Rs_
  {
    // float radius_;
    // double aspect_ratio_;
    float dist_2_target_;
    cv::Rect2f Rect_;
    cv::Point2f center_;
    
    Rs_ (float dist_2_target, cv::Rect2f Rect, cv::Point2f center) :
                      dist_2_target_(dist_2_target), Rect_(Rect), center_(center)
    {
    }

    // WaterfallLight (float radius, double aspect_ratio, cv::Rect2f R_Rect, cv::Point2f center) :
    //                radius_(radius), aspect_ratio_(aspect_ratio), R_Rect_(R_Rect), center_(center)
    // {
    // }
    Rs_ () = default;
    ~Rs_ () = default;
  };

  class OpenVINO_rune {
  private:
    std::string model_path_;
    std::string red_model_path_;
    std::string blue_model_path_;
    bool isRed_;
    int num_keypoints_;
    cv::Size target_size_;
    float conf_threshlod_;
    float iou_threshlod_;
    Eigen::Matrix<float, 3, 3> transform_matrix_;
    std::chrono::high_resolution_clock::time_point last_stamp_ = std::chrono::high_resolution_clock::now();
    std::shared_ptr<ov::Model> model_;
    std::string infer_device_ = "GPU";
    std::shared_ptr<ov::CompiledModel> compiled_model_;
    std::shared_ptr<ov::InferRequest> infer_request_;
    ov::element::Type element_type_ = ov::element::f32;
    cv::Mat blob_;
    ov::Tensor input_tensor_;
    cv::Mat output_buffer_;

    private:
    bool   angle_initialized_ = false;      // 是否已初始化
    double last_confirmed_angle_    = 0.0;        // 上一帧的原始角度（[0,2π)）
    double total_unwrapped_   = 0.0;        // 累积展开后的角度
    int  angle_jump_count_      = 5;      // 叶片数量
    int  num_blades_            = 5;      // 叶片数量
    const double sector_angle_    = 2 * M_PI / num_blades_;  // 每片扇区角度
    double last_valid_angle_ = 0.0;        // 上一次有效连续角度

    void letterBox(cv::Mat& img);

    bool generateCandidates(std::array<std::vector<PosePoints>, NUM_CLASS>& points_info, const cv::Mat& output_buffer, float box_threshlod);

    bool updateRecInfo(std::array<std::vector<PosePoints>, NUM_CLASS>& points_info);
    
    float calculate_iou(cv::Rect a, cv::Rect b);

    std::array<std::vector<PosePoints>, NUM_CLASS> nms(std::array<std::vector<PosePoints>, NUM_CLASS>& points_info);

    void transform_points_letbox_2_realimg(std::vector<cv::Point2f>& points_info);
    void transform_points_letbox_2_realimg(cv::Rect &rect);

    // 用传统视觉找流水灯和R标
    void preprocess(cv::Mat img);

    void findR(std::unique_ptr<cv::Mat>& img_bin_);

    void waterfallLightfilter();
  
  public:
    std::deque<double> now_angles_;
    double last_angle_before_saltation_ = 0.0;
    double last_angle_ = 0.0;
    double last_diff_angle_ = 0.0;      /* 上一次角度差 */
    double angle0_offset_target_ = 0.0; /* 到达目标角度偏移量 */
    double angle_offset_ = 0.0;         /* 每一次角度变化的偏移量 */
    double dif_angle_ = 0.0;
    double fanblade_angle_0_ = 0;
    bool fan_angle_is_init_ = false;
    unsigned int error_angle_count_ = 0;
    int fanblade_id_ = 0;
    std::chrono::high_resolution_clock::time_point last_time_;
    RuneRotationStatue rune_rotation_ = RuneRotationStatue::NONE;
    RuneRotationStatue last_rune_rotation_ = RuneRotationStatue::NONE;

    //旋转判断相关
    int error_rotation_count_{};
    int rotation_count_ = 0;
    Eigen::Vector2f last_vec_{0,0};
    Eigen::Vector2f now_vec_{0,0};

    OpenVINO_rune(std::string red_model_path, std::string blue_model_path, bool isRed, cv::Size target_size, float iou_threshlod);
    OpenVINO_rune(std::string model_path, cv::Size target_size, float conf_threshlod, float iou_threshlod);
    ~OpenVINO_rune();

    void preprocess(cv::Mat& img, ov::element::Type type);

    bool infer();

    std::array<std::vector<PosePoints>, NUM_CLASS> postprocess();

    std::array<std::vector<PosePoints>, NUM_CLASS> detect(cv::Mat img);

    void optimizePoints(std::vector<cv::Point2f>& points, cv::Mat& img_bin);

    cv::Mat draw_pose(cv::Mat& img, std::array<std::vector<PosePoints>, NUM_CLASS>& points_info);

    void findR(cv::Mat img_raw);

    RuneRotationStatue judgeRotation(Eigen::Vector2f now_vec, Eigen::Vector2f last_vec);

    bool checkContinuous(double angle);

    void updateAngle(double angle);
    
    float CrossMultplication(Eigen::Vector2f v1, Eigen::Vector2f v2);

    void normAngle(double& angle);

    int findMinAngleId();
  };
}
