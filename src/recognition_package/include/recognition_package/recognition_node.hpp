/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 21:08:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-01 22:38:24
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/include/recognition_package/recognition_node.hpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef RECOGNITION_PACKAGE__RECOGNITION_NODE_HPP_
#define RECOGNITION_PACKAGE__RECOGNITION_NODE_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

// CV_Bridge
#include <cv_bridge/cv_bridge.h>

// C++
// clang-format off
#include <ranges>
#include <memory>
#include <charconv>
#include <string>
#include <vector>
#include <chrono>
#include <string_view>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "autoaim_sys_interfaces/msg/armor.hpp"
#include "autoaim_sys_interfaces/msg/armors.hpp"

// OpenCV
#include <opencv2/opencv.hpp>

#include "recognition_package/NumClassifier.hpp"
#include "recognition_package/SolvePose.hpp"
// clang-format on

namespace rm
{
/**
 * @brief 识别
 *
 * 识别装甲板
 */
class RecognitionNode : public rclcpp::Node
{
  // 定义话题名
  const std::string kSubImageTopicName_ = "/camera/image_raw";
  const std::string kSubCameraInfoTopicName_ = "/camera/camera_info";
  const std::string kPubArmorsTopicName_ = "/autoaim/armors";

  /**
 * @brief 状态
 */
  enum class Status
  {
    OK = 1,   /**< 正常*/
    ERROR = 0 /**< 错误*/
  };
  /**
 * @brief 物体颜色
 */
  enum class LightColor
  {
    UNKNOW = 0, /**< 未知颜色*/
    RED = 1,    /**< 红色*/
    BLUE = 2    /**< 蓝色*/
  };
  /**
 * @brief 装甲板尺寸
 */
  enum class ArmorSize
  {
    SMALL = 0, /**< 小装甲板*/
    BIG = 1    /**< 大装甲板*/
  };
  enum class ArmorLabel
  {
    NEGATIVE = 0, /**< 负样本*/
    ONE = 1,      /**< 一号装甲板*/
    TWO = 2,      /**< 二号装甲板*/
    THREE = 3,    /**< 三号装甲板*/
    FOUR = 4,     /**< 四号装甲板*/
    FIVE = 5,     /**< 五号装甲板*/
    OUTPOST = 6,  /**< 前哨站装甲板*/
    SENTRY = 7,   /**< 哨兵装甲板*/
    BASE = 8      /**< 基地装甲板*/
  };

  /**
 * @brief 灯条
 */
  using LightBar = cv::RotatedRect;

  /**
 * @brief 灯条对
 */
  struct LightBarCouple
  {
    LightBar left_lightbar;  /**< 左灯条*/
    LightBar right_lightbar; /**< 右灯条*/
    /**
     * @brief 构造灯条对
     * @param left 左灯条
     * @param right 右灯条
     */
    LightBarCouple(const cv::RotatedRect & left, const cv::RotatedRect & right)
    : left_lightbar(left), right_lightbar(right)
    {
    }
  };
  /**
 * @brief 装甲板
 */
  struct Armor
  {
    std::array<cv::Point2d, 4> armor_angle_points;    /**< 装甲板四个角点*/
    std::array<cv::Point2f, 4> lightbar_angle_points; /**< 灯条对四个角点*/
    cv::Point2d center_2d;                            /**< 装甲板2D中心点*/
    cv::Mat t_vec;                                    /**< 装甲板3D中心点*/
    cv::Mat r_vec;                                    /**< 装甲板3D旋转向量*/
    std::string armor_label{};                        /**< 装甲板类型*/
    double label_confidence = 0.0;                    /**< 装甲板类型置信度*/
    ArmorSize armor_size = ArmorSize::SMALL;          /**< 装甲板尺寸*/
    rclcpp::Time time_stamp;                          /**< 时间戳 */
  };

public:
  explicit RecognitionNode(const rclcpp::NodeOptions & options);
  ~RecognitionNode();

private:
  bool debug_ = false;
  // 参数
  struct Params
  {
    double binarization_threshold_min = 0.0; /**< 二值化阈值 */
    double contour_h_w_ratio_min = 0.0;      /**< 灯条长宽比最小值 */
    double contour_h_w_ratio_max = 0.0;      /**< 灯条长宽比最大值 */
    double contour_area_min = 0.0;           /**< 灯条面积最小值 */
    double contour_area_max = 0.0;           /**< 灯条面积最大值 */
    double contour_fit_degree_min = 0.0;     /**< 灯条拟合度最小值 */
    double lightbar_length_min = 0.0;        /**< 灯条长度最小值 */
    double angle_diff_max = 0.0;             /**< 灯条角度差最大值 */
    double length_ratio_min = 0.0;           /**< 灯条长度比最大值*/
    double mean_length_dist_ratio_min = 0.0; /**< 灯条长度-距离比例最小值 */
    double mean_length_dist_ratio_max = 0.0; /**< 灯条长度-距离比例最大值 */
    double armor_perpendicularity_max = 0.0; /**< 装甲板垂直度(degree) */
    double dnn_threshold = 0.0;              /**< DNN阈值 */

    double lightbar_length = 0.0;   /**< 灯条长度 */
    double small_armor_width = 0.0; /**< 小装甲板宽度 */
    double big_armor_width = 0.0;   /**< 大装甲板宽度 */

    std::array<cv::Point3f, 4> small_armor_object{}; /**< 小装甲板3D点 */
    std::array<cv::Point3f, 4> big_armor_object{};   /**< 大装甲板3D点 */
  };
  Params params_{};

  struct CameraInfo
  {
//    cv::Mat camera_matrix = cv::Mat::ones(3, 3, CV_64FC1);
    std::array<double, 9> camera_matrix;
    std::vector<double> dist_coeffs;
    size_t image_width = 1440;
    size_t image_height = 1280;
  };
  CameraInfo camera_info_;

  LightColor enemy_color_ = LightColor::RED; /**< 敌方颜色 */

  const std::shared_ptr<cv::Mat> src_img_ = std::make_shared<cv::Mat>(); /**< 原图 */
  const std::shared_ptr<std::array<cv::Mat, 3>> channel_imgs_ =
    std::make_shared<std::array<cv::Mat, 3>>();                             /**< 通道图 */
  const std::shared_ptr<cv::Mat> gray_img_ = std::make_shared<cv::Mat>();   /**< 灰度图 */
  const std::shared_ptr<cv::Mat> binary_img_ = std::make_shared<cv::Mat>(); /**< 二值图 */
  const std::shared_ptr<cv::Mat> debug_img_ = std::make_shared<cv::Mat>();  /**< 调试照片 */

  const std::shared_ptr<NumClassifier> num_classifier_; /**< 数字分类器 */
  const std::shared_ptr<SolvePose> solve_;              /**< 姿态解算器 */

  /**
     * @brief 识别
     * @param src_img 原图
     * @param armors 装甲板
     * @return Status 状态
     */
  [[nodiscard("For safety")]] Status detect(
    const std::shared_ptr<cv::Mat> & src_img, const std::shared_ptr<std::vector<Armor>> & armors);

  /**
     * @brief 预处理
     * @param src_img 原图
     * @param dst_img 目标图
     * @return Status 状态
     */
  [[nodiscard("For safety")]] Status preProcess(
    const std::shared_ptr<cv::Mat> & src_img, const std::shared_ptr<cv::Mat> & dst_img);

  /**
     * @brief 查找灯条
     * @param src_img 原图
     * @param lightbars 目标灯条
     * @return Status 状态
     */
  [[nodiscard("For safety")]] Status findLightbar(
    const std::shared_ptr<cv::Mat> & binary_img,
    const std::shared_ptr<std::vector<LightBar>> & lightbars);

  /**
     * @brief 匹配灯条对
     * @param lightbars 灯条
     * @param lightbar_couples 灯条对
     * @return Status 状态
     */
  [[nodiscard("For safety")]] Status matchLightbarCouple(
    const std::shared_ptr<std::vector<LightBar>> & lightbars,
    const std::shared_ptr<std::vector<LightBarCouple>> & lightbar_couples);

  /**
     * @brief 匹配装甲板
     * @param lightbar_couples 灯条对
     * @param armors 装甲板
     * @return Status 状态
     */
  [[nodiscard("For safety")]] Status getArmor(
    const std::shared_ptr<std::vector<LightBarCouple>> & lightbar_couples,
    const std::shared_ptr<std::vector<Armor>> & armors);

  /**
     * @brief 判断装甲板尺寸
     * @param armor 装甲板
     * @return ArmorSize 装甲板尺寸
     */
  ArmorSize judgeArmorSize(const std::array<cv::Point2f, 4> & angle_points) const;

  /**
     * @brief 判断装甲板颜色
     * @param channel_imgs 通道图
     * @param lightbar 灯条
     * @return LightColor 装甲板颜色
     */
  LightColor judgeColor(
    const std::array<cv::Mat, 3> & channel_imgs, const cv::RotatedRect & lightbar);

  /**
     * @brief 图像回调函数
     * @param image_msg 图像消息
     */
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & image_msg);

  /**
     * @brief 相机参数回调函数
     * @param image_msg 相机参数消息
     */
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg);

  /**
     * @brief 从ROS2参数服务器定义参数
     */
  void declareParams();
  /**
     * @brief 从ROS2参数服务器更新参数
     */
  void paramsUpdater();

  void checkParams();

  rclcpp::Publisher<autoaim_sys_interfaces::msg::Armors>::SharedPtr pub_armors_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;

  rclcpp::TimerBase::SharedPtr time_;

private:
  /**
 * @brief 计算给定参数的平方值
 *
 * @tparam T 参数类型
 * @param t 给定参数
 * @return double 参数的平方值
 */
  template <typename T>
  inline double square(const T & t) const
  {
    return t * t;
  }

  /**
 * @brief 计算平面上两个点之间的欧几里德距离
 *
 * @tparam T 点的类型
 * @param t1 第一个点
 * @param t2 第二个点
 * @return double 两个点之间的欧几里德距离
 */
  template <typename T>
  inline double dist2D(const T & t1, const T & t2) const
  {
    return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y));
  }

  /**
 * @brief 计算三维空间中两个点之间的欧几里德距离
 *
 * @tparam T 点的类型
 * @param t1 第一个点
 * @param t2 第二个点
 * @return double 两个点之间的欧几里德距离
 */
  template <typename T>
  inline double dist3D(const T & t1, const T & t2) const
  {
    return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y) + square(t1.z - t2.z));
  }

  /**
 * @brief 检查一个矩形是否在给定的图像大小范围内
 *
 * @tparam T 矩形的类型
 * @param t 要检查的矩形
 * @param size 图像大小
 * @return 矩形是否图像范围内
 */
  template <typename T>
  inline bool checkRectSafe(const T & t, const cv::Size & size) const
  {
    if (
      t.x < 0 || t.y < 0 || t.width < 0 || t.width > size.width || t.height < 0 ||
      t.height > size.height || t.x + t.width > size.width || t.y + t.height > size.height ||
      t.height > size.height)
      return false;

    return true;
  }

  /**
 * @brief 将一个矩形调整为在给定的图像大小范围内
 *
 * @tparam T 矩形的类型
 * @param t 要调整的矩形（输入参数），如果超出图像范围，会被调整为在图像内部
 * @param size 图像大小
 * @return true 调整后的矩形在图像范围内\\
 * @return false 调整后的矩形超出图像范围，调整为完全包含图像
 */
  template <typename T>
  bool makeRectSafe(T * t, const cv::Size & size)
  {
    if (t->x < 0) t->x = 0;
    if (t->width > size.width) t->width = size.width;
    if (t->x + t->width > size.width) t->x = size.width - t->width;
    if (t->y < 0) t->y = 0;
    if (t->height > size.height) t->height = size.height;
    if (t->y + t->height > size.height) t->y = size.height - t->height;
    if (t->width <= 0 || t->height <= 0)
    {
      // 如果矩形的宽度或高度小于等于0，将矩形调整为完全包含图像
      t->x = 0;
      t->y = 0;
      t->width = size.width;
      t->height = size.height;
      return false;
    }
    return true;
  }
};
}  // namespace rm
#endif  // RECOGNITION_PACKAGE__RECOGNITION_NODE_HPP_
