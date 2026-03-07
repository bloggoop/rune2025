/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 21:08:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/include/recognition_package/recognition_node.hpp
 * @Description: Recognition Node.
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
#include <utility>
#include <vector>
#include <chrono>
#include <string_view>
#include <unordered_map>
#include <type_traits>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <image_transport/publisher.hpp>

#include "autoaim_sys_interfaces/msg/armor.hpp"
#include "autoaim_sys_interfaces/msg/unit.hpp"
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/debug_expense.hpp"

// OpenCV
#include <opencv2/opencv.hpp>

#include "recognition_package/NumClassifier.hpp"
#include "recognition_package/SolvePose.hpp"

#include "recognition_package/readerwritercircularbuffer.h"
// clang-format on


namespace rm
{
/**
 * @brief 计算执行时间
 * @param func 待计算函数
 * @param args 参数
 * @return 有返回值时返回结果和时间，无返回值时返回时间
 */
template<typename Func, typename ...Args>
inline auto compute_expense(Func&& func, Args&&...args)
{
  using ResultType = decltype(std::invoke(std::forward<Func>(func), std::forward<Args>(args)...));

  const auto start = std::chrono::high_resolution_clock::now();

  if constexpr (std::is_void_v<ResultType>)
  {
    std::invoke(std::forward<Func>(func), std::forward<Args>(args)...);
    const auto end = std::chrono::high_resolution_clock::now();
    
    return std::chrono::duration_cast<std::chrono::microseconds>(end - start);
  }
  else
  {
    ResultType result = std::invoke(std::forward<Func>(func), std::forward<Args>(args)...);
    const auto end = std::chrono::high_resolution_clock::now();

    return std::make_pair(std::move(result), std::chrono::duration_cast<std::chrono::microseconds>(end - start));
  }
}

template <class T>
concept Point2D = requires(T &t)
{
  t.x; t.y;
};

template <class T>
concept Point3D = requires(T &t)
{
  t.x; t.y; t.z;
};

template <class T>
concept Rect = requires(T &t)
{
  t.x; t.y; t.height; t.width;
};

/**
 * @brief 识别
 *
 * 识别装甲板
 */
class RecognitionNode : public rclcpp::Node
{
  /**
   * @brief 节点状态
  */
  enum class NodeStatus
  {
    ON_DEACTIVATE = 0, /**< 停用*/
    ON_ACTIVATE   = 1  /**< 激活*/
  };

  /**
 * @brief 物体颜色
 */
  enum class LightColor
  {
    RED    = 1, /**< 红色*/
    BLUE   = 2  /**< 蓝色*/
  };
  /**
 * @brief 装甲板尺寸
 */
  enum class ArmorSize
  {
    SMALL = 0, /**< 小装甲板*/
    BIG   = 1  /**< 大装甲板*/
  };

  using ImageChannels = std::array<cv::Mat, 3>; // 通道图
  using LightBar      = cv::RotatedRect;        // 灯条
  using LightBars     = std::vector<LightBar>;  // 灯条组

  /**
 * @brief 灯条对
 */
  struct LightBarCouple
  {
    LightBar left_lightbar;  /**< 左灯条*/
    LightBar right_lightbar; /**< 右灯条*/

    LightBarCouple(cv::RotatedRect left, cv::RotatedRect right)
    : left_lightbar(std::move(left)), right_lightbar(std::move(right)) {}
  };
  using LightBarCouples = std::vector<LightBarCouple>; // 灯条对组

  /**
 * @brief 装甲板
 */
  struct Armor
  {
    std::array<cv::Point2f, 4> armor_angle_points;                  /**< 装甲板四个角点*/
    std::array<cv::Point2f, 4> lightbar_angle_points;               /**< 灯条对四个角点*/
    std::array<cv::Point2f, 6> lightbar_angle_points_6;             /**< 灯条对6个角点*/
    std::array<cv::Point3f, 4>  object_points;                      /*装甲板的世界坐标系下的3D点*/
    float                      l_angle;
    float                      r_angle;
    cv::RotatedRect            left_lightbar;
    cv::RotatedRect            right_lightbar;
    cv::Point2d                center_2d;                           /**< 装甲板2D中心点*/
    cv::Mat                    t_vec;                               /**< 装甲板3D中心点*/
    cv::Mat                    r_vec;                               /**< 装甲板3D旋转向量*/
    std::string                armor_label;                         /**< 装甲板类型*/
    double                     label_confidence = 0.0;              /**< 装甲板类型置信度*/
    ArmorSize                  armor_size       = ArmorSize::SMALL; /**< 装甲板尺寸*/
    rclcpp::Time               time_stamp;                          /**< 时间戳 */
    std::vector<cv::Mat> t_vecs;
    std::vector<cv::Mat> r_vecs;
    std::vector<double> reproj_errors;
  };
  using Armors = std::vector<Armor>; // 装甲板组

  using ContourModes = cv::ContourApproximationModes;

  const std::unordered_map<std::string, int> label_2_index =
    {
      {"One",     0},
      {"Two",     1},
      {"Three",   2},
      {"Four",    3},
      {"Five",    4},
      {"Outpost", 5},
      {"Sentry",  6},
      {"Base",    7},
    };
public:
  explicit RecognitionNode(const rclcpp::NodeOptions & options);

private:
  // 参数
  struct Params
  {
    ContourModes find_contours_mode           = cv::CHAIN_APPROX_NONE; /**< 轮廓拟合方法 */
    double       binarization_threshold_min   = 0.0;                   /**< 二值化阈值 */
    double       contour_h_w_ratio_min        = 0.0;                   /**< 灯条长宽比最小值 */
    double       contour_h_w_ratio_max        = 0.0;                   /**< 灯条长宽比最大值 */
    double       contour_area_min             = 0.0;                   /**< 灯条面积最小值 */
    double       contour_area_max             = 0.0;                   /**< 灯条面积最大值 */
    double       contour_fit_degree_min       = 0.0;                   /**< 灯条拟合度最小值 */
    double       lightbar_length_min          = 0.0;                   /**< 灯条长度最小值 */
    double       angle_diff_max               = 0.0;                   /**< 灯条角度差最大值 */
    double       length_ratio_min             = 0.0;                   /**< 灯条长度比最大值*/
    double       mean_length_dist_ratio_min   = 0.0;                   /**< 灯条长度-距离比例最小值 */
    double       mean_length_dist_ratio_max   = 0.0;                   /**< 灯条长度-距离比例最大值 */
    double       armor_perpendicularity_max   = 0.0;                   /**< 装甲板垂直度(degree) */

    double       classifier_threshold         = 0.0;                   /**< 数字识别推理置信度 */

    double       lightbar_length              = 0.0;                   /**< 灯条长度 */
    double       small_armor_width            = 0.0;                   /**< 小装甲板宽度 */
    double       big_armor_width              = 0.0;                   /**< 大装甲板宽度 */

    std::array<cv::Point3f, 4> small_armor_object{};                   /**< 小装甲板3D点 */
    std::array<cv::Point3f, 4> big_armor_object{};                     /**< 大装甲板3D点 */
  };

  // 相机参数
  struct CameraInfo
  {
    cv::Mat camera_matrix = cv::Mat::ones(3, 3, CV_64FC1);
    std::vector<double> dist_coeffs;
    size_t image_width  = 1440;
    size_t image_height = 1280;
  };

  // 推理模型地址
  struct ModelPath
  {
    std::string model_01;
    std::string model_cla8;
    std::string model_all;
  };

  struct DebugParams
  {
    bool src                 = false; /**< 显示原图 */
    bool rec                 = true;  /**< 显示识别图 */
    bool thr                 = false;
    bool classifier_input    = false; /**< 显示数字识别输入 */
    bool lightbar_area       = false; /**< 显示面积筛除 */
    bool lightbar_fit_degree = false; /**< 显示拟合度筛除 */
    bool lightbar_angle      = false; /**< 显示角度筛除 */
    bool lightbar_h_w_ratio  = false; /**< 显示长宽比筛除 */
    bool enemy_lightbar      = false; /**< 显示敌方灯条 */
    bool perpendicularity    = false; /**< 显示垂直度筛除 */
    bool angle_diff          = false; /**< 显示灯条对角度筛除 */
    bool length_ratio        = false; /**< 显示灯条对长度比筛除 */
    bool dist_length_ratio   = false; /**< 显示灯条对距离比筛除 */
    bool classifier          = true;  /**< 显示数字识别 */
  };

  struct DebugExpense
  {
      std::chrono::microseconds split;
      std::chrono::microseconds cvtColor;
      std::chrono::microseconds threshold;
      std::chrono::microseconds findLightbar;
      std::chrono::microseconds findContours;
      std::chrono::microseconds matchLightbarCouple;
      std::chrono::microseconds getArmor;
      std::chrono::microseconds classifier;
      std::chrono::microseconds debug;
      std::chrono::microseconds total;
      std::chrono::microseconds net_total;
  };



#define MAKE_CONST_UNIQUE(type, name) const std::unique_ptr<type> name = std::make_unique<type>()
#define DEFINE_UNIQUE(type, name) std::unique_ptr<type> name
  // 定义话题名
  std::string sub_image_topic_name_                  = "/camera/front/capture";
  std::string sub_camera_info_topic_name_            = "/camera/front/camera_info";
  std::string pub_armors_topic_name_                 = "/autoaim/units";
  std::string pub_debug_src_topic_name_              = "/debug/src_image";
  std::string pub_debug_rec_topic_name_              = "/debug/rec_image";
  std::string pub_debug_thr_topic_name_              = "/debug/thr_image";
  std::string pub_debug_classifier_input_topic_name_ = "/debug/classifier_input_image";
  std::string pub_debug_expense_topic_name_          = "/debug/expense";
  NodeStatus   node_status_  = NodeStatus::ON_ACTIVATE;      /**< 节点状态 */
  LightColor   enemy_color_ = LightColor::RED;              /**< 敌方颜色 */
  Params       params_        {};                           /**< 自瞄参数 */
  CameraInfo   camera_info_   {};                           /**< 相机参数 */
  ModelPath    model_path_    {};                           /**< 推理模型地址 */
  bool         debug_       = false;                        /**< 调试模式 */
  DebugParams  debug_params_  {};                           /**< 调试参数 */
  DebugExpense debug_expense_ {};                           /**< 开销分析 */
  MAKE_CONST_UNIQUE   (cv::Mat,         bayer_image_);        /**< BayerBG8 */
  MAKE_CONST_UNIQUE   (cv::Mat,         src_image_);        /**< 原图 */
  MAKE_CONST_UNIQUE   (ImageChannels,   channel_imgs_);     /**< 通道图 */
  MAKE_CONST_UNIQUE   (cv::Mat,         gray_img_);         /**< 灰度图 */
  MAKE_CONST_UNIQUE   (cv::Mat,         binary_img_);       /**< 二值图 */
  MAKE_CONST_UNIQUE   (LightBars,       lightbars_);        /**< 灯条组 */
  MAKE_CONST_UNIQUE   (LightBarCouples, lightbar_couples_); /**< 灯条对组 */
  MAKE_CONST_UNIQUE   (Armors,          armors_);           /**< 装甲板组 */
  DEFINE_UNIQUE       (NumClassifier,   num_classifier_);   /**< 数字分类器 */
  MAKE_CONST_UNIQUE   (SolvePose,       solve_);            /**< 姿态解算器 */
  MAKE_CONST_UNIQUE   (cv::Mat,         debug_img_);        /**< 调试照片 */
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr                sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr           sub_camera_info_;

  rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr       pub_units_;

  rclcpp::TimerBase::SharedPtr                                            time_;
  rclcpp::TimerBase::SharedPtr                                            status_time_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::DebugExpense>::SharedPtr pub_debug_expense_;
  image_transport::Publisher                                              debug_src_image_pub_;
  image_transport::Publisher                                              debug_rec_image_pub_;
  image_transport::Publisher                                              debug_thr_image_pub_;
  image_transport::Publisher                                              debug_classifier_input_pub_;
#undef MAKE_CONST_UNIQUE
#undef DEFINE_UNIQUE

  moodycamel::BlockingReaderWriterCircularBuffer<sensor_msgs::msg::Image::SharedPtr> image_buffer_{15};
  std::jthread image_thread_;

  /**
     * @brief 识别
     * @param src_img 原图
     * @param armors 装甲板
     */
  void
  detect(
    const cv::Mat & src_img,
    const std::unique_ptr<Armors> & armors);

  /**
     * @brief 查找灯条
     * @param src_img 原图
     * @param lightbars 目标灯条
     */
  void
  findLightbar(
    const cv::Mat & binary_img,
    const std::unique_ptr<LightBars> & lightbars);

  /**
     * @brief 匹配灯条对
     * @param lightbars 灯条
     * @param lightbar_couples 灯条对
     */
  void
  matchLightbarCouple(
    const LightBars & lightbars,
    const std::unique_ptr<LightBarCouples> & lightbar_couples);

  /**
     * @brief 匹配装甲板
     * @param lightbar_couples 灯条对
     * @param armors 装甲板
     */
  void
  getArmor(
    const LightBarCouples & lightbar_couples,
    const std::unique_ptr<Armors> & armors);

  /**
     * @brief 判断装甲板尺寸
     * @param armor 装甲板
     * @return ArmorSize 装甲板尺寸
     */
  ArmorSize
  judgeArmorSize(const std::array<cv::Point2f, 4> & angle_points) const;

  /**
     * @brief 判断装甲板颜色
     * @param channel_imgs 通道图
     * @param lightbar 灯条
     * @return LightColor 装甲板颜色
     */
  LightColor
  judgeColor(
    const ImageChannels& channel_imgs,
    const cv::RotatedRect& lightbar);

  /**
   * @brief 判断单位类型
   * @param armor_label 装甲板标签
   * @param armor_size 装甲板尺寸
  */
  std::string getUnitType
  (const std::string& armor_label,
   const ArmorSize& armor_size) const;
  /**
     * @brief 图像回调函数
     * @param image_msg 图像消息
     */
  void
  imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& image_msg);

  /**
     * @brief 相机参数回调函数
     * @param image_msg 相机参数消息
     */
  void
  cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg);

  void statusUpdate();
  
  /**
     * @brief 从ROS2参数服务器定义参数
     */
  void declareParams();
  /**
     * @brief 从ROS2参数服务器加载参数
     */
  void loadParams();
  /**
     * @brief 从ROS2参数服务器更新参数
     */
  void paramsUpdater();
  /**
     * @brief 从ROS2参数服务器检查参数
     */
  void checkParams();
private:
  /**
 * @brief 计算给定参数的平方值
 *
 * @tparam T 参数类型
 * @param t 给定参数
 * @return double 参数的平方值
 */
  template <typename T>
  constexpr inline T
  square(const T & t) const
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
  template <Point2D T>
  constexpr inline double
  dist2D(const T & t1, const T & t2) const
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
  template <Point3D T>
  constexpr inline double
  dist3D(const T & t1, const T & t2) const
  {
    return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y) + square(t1.z - t2.z));
  }

  static constexpr double rad2deg(double rad) noexcept
  {
    constexpr double RAD_TO_DEG = 180.0 / M_PI;
    return rad * RAD_TO_DEG;
  }
  static constexpr double deg2rad(double deg) noexcept
  {
    constexpr double DEG_TO_RAD = M_PI / 180.0;
    return deg * DEG_TO_RAD;
  }

  /**
 * @brief 检查一个矩形是否在给定的图像大小范围内
 *
 * @tparam T 矩形的类型
 * @param t 要检查的矩形
 * @param size 图像大小
 * @return 矩形是否图像范围内
 */
  template <Rect T>
  constexpr inline bool
  checkRectSafe(const T & t, const cv::Size & size) const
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
  template <Rect T>
  constexpr bool
  makeRectSafe(T & t, const cv::Size & size)
  {
    if (t.x < 0) t.x = 0;
    if (t.width > size.width) t.width = size.width;
    if (t.x + t.width > size.width) t.x = size.width - t.width;
    if (t.y < 0) t.y = 0;
    if (t.height > size.height) t.height = size.height;
    if (t.y + t.height > size.height) t.y = size.height - t.height;
    if (t.width <= 0 || t.height <= 0)
    {
      // 如果矩形的宽度或高度小于等于0，将矩形调整为完全包含图像
      t.x = 0;
      t.y = 0;
      t.width = size.width;
      t.height = size.height;
      return false;
    }
    return true;
  }
  /**
 * @brief 在图像上绘制轮廓和相关参数
 *
 * @param img 输入的图像，轮廓将在此图像上绘制
 * @param Contour 要绘制的轮廓点集
 * @param ContourColor 轮廓颜色，用于绘制轮廓的颜色
 * @param TextLeftCenter 文本左上角中心点坐标，用于确定文本位置
 * @param text 要显示的文本内容
 * @param parameter 相关参数值
 * @param TextColor 文本颜色，用于绘制文本的颜色
 */
  static inline void
  drawContoursParameter(
    cv::Mat                      & img,
    const std::vector<cv::Point> & Contour,
    const cv::Scalar             & ContourColor,
    const cv::Point2f            & TextLeftCenter,
    const std::string            & text,
    const double                   parameter,
    const cv::Scalar             & TextColor)
  {
    static std::vector<std::vector<cv::Point>> wrongContours;
    wrongContours.push_back(Contour);
    cv::drawContours(img, wrongContours, -1, ContourColor, 1); // 输入的轮廓组,每组轮廓必须由vector点集构成

    cv::putText(
      img,
      text + ": " + std::to_string(parameter),
      cv::Point2f(TextLeftCenter.x - 40, TextLeftCenter.y - 5),
      cv::FONT_HERSHEY_SIMPLEX, 1, TextColor, 1, 4);
    wrongContours.pop_back();
  }

  /**
 * @brief 在图像上绘制旋转矩形和相关参数
 *
 * @param img 输入的图像，旋转矩形和文本将在此图像上绘制
 * @param leftLight 左侧旋转矩形对象
 * @param rightLight 右侧旋转矩形对象
 * @param RectColor 旋转矩形的颜色，用于绘制旋转矩形的边界线和顶点
 * @param TextLeftCenter 文本左上角中心点坐标，用于确定文本位置
 * @param text 要显示的文本内容
 * @param parameter 相关参数值
 * @param TextColor 文本颜色，用于绘制文本的颜色
 */
  static inline void
  drawRectParameter(
    cv::Mat                   & img,
    const cv::RotatedRect     & leftLight,
    const cv::RotatedRect     & rightLight,
    const cv::Scalar          & RectColor,
    const cv::Point2f         & TextLeftCenter,
    const std::string         & text,
    const double                parameter,
    const cv::Scalar          & TextColor)
  {
    std::array<cv::Point2d, 4> armor_unit;
    armor_unit[0] = (cv::Point2d(leftLight.center.x - cos(CV_PI * (leftLight.angle + 90) / 180) * leftLight.size.height, leftLight.center.y - sin(CV_PI * (leftLight.angle + 90) / 180) * leftLight.size.height));
    armor_unit[1] = (cv::Point2d(rightLight.center.x - cos(CV_PI * (rightLight.angle + 90) / 180) * rightLight.size.height, rightLight.center.y - sin(CV_PI * (rightLight.angle + 90) / 180) * rightLight.size.height));
    armor_unit[2] = (cv::Point2d(rightLight.center.x + cos(CV_PI * (rightLight.angle + 90) / 180) * rightLight.size.height, rightLight.center.y + sin(CV_PI * (rightLight.angle + 90) / 180) * rightLight.size.height));
    armor_unit[3] = (cv::Point2d(leftLight.center.x + cos(CV_PI * (leftLight.angle + 90) / 180) * leftLight.size.height, leftLight.center.y + sin(CV_PI * (leftLight.angle + 90) / 180) * leftLight.size.height));

    cv::line(img, armor_unit[0], armor_unit[1], RectColor, 2, 0);
    cv::line(img, armor_unit[1], armor_unit[2], RectColor, 2, 0);
    cv::line(img, armor_unit[2], armor_unit[3], RectColor, 2, 0);
    cv::line(img, armor_unit[3], armor_unit[0], RectColor, 2, 0);

    cv::circle(img, armor_unit[0], 2, RectColor, 2, 0);
    cv::circle(img, armor_unit[1], 5, RectColor, 2, 0);
    cv::circle(img, armor_unit[2], 8, RectColor, 2, 0);
    cv::circle(img, armor_unit[3], 11, RectColor, 2, 0);

    cv::putText(
      img,
      text + ": " + std::to_string(parameter),
      cv::Point2f(TextLeftCenter.x - 40, TextLeftCenter.y - 5),
      cv::FONT_HERSHEY_SIMPLEX, 1, TextColor, 1, 4);
  }
};
}  // namespace rm
#endif  // RECOGNITION_PACKAGE__RECOGNITION_NODE_HPP_
