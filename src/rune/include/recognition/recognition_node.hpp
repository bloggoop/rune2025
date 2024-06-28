/**
 * @file recognition_node.hpp
 * @author Bin Li (lybin1336258176@outlook.com)
 * @brief 接收真实相机传的图像，进一步处理和识别，判断待击打大符，并将待击打大符位置信息传递给预测节点
 * @date 2023-10-07
 * @version 0.1
 * 
 * @copyright Copyright (c) 2023 by Bin Li
 * 
 */

#ifndef RECOGNITION_NODE_HPP_
#define RECOGNITION_NODE_HPP_

#include <cv_bridge/cv_bridge.h>
#include <Eigen/Eigen>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "rune_sys_interfaces/msg/fanblade.hpp"
#include "solvepose.hpp"

#include <opencv2/opencv.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <memory>

// In CompetitionMode, T is equivalent to the mirrored Moon, and R is equivalent to the small arrow of the water lamp
// If using competition mode, change: config, pnp, camera-param
// competiton mode: expo: 400.0 gain: 6.0
// home-test mode: expo: 1000.0 gain: 8.0
#define CompetitionMode 1

namespace rune
{
class RecognitionNode : public rclcpp::Node
{
public:
  RecognitionNode(const rclcpp::NodeOptions & options);
  ~RecognitionNode();

  /**
   * @brief 节点状态
   */
  enum class NodeStatus {
    ON_DEACTIVATE = 0, /**< 停用*/
    ON_ACTIVATE   = 1  /**< 激活*/
  };

  /**
   * @brief Moon框状态
   */
  enum class Statue {
    NO_MATCHING, /**< 未匹配*/
    MATCHING     /**< 已匹配*/
  };

  /**
   * @brief 判断当前帧的扇叶与上一帧的扇叶是否接近重合
   */
  enum class FanbladeStatue {
    NO_MATCHING, /**< 未匹配*/
    MATCHING     /**< 已匹配*/
  };

  enum class LightColor {
    RED  = 1, /**< 红色*/
    BLUE = 2  /**< 蓝色*/
  };

  struct RosTopicName
  {
    std::string SubImgTopicName           = "/camera/front/capture";     /**< 接收的原图*/
    std::string SubCameraInfoName         = "/camera/front/camera_info"; /**< 接收相机信息*/
    std::string PubFanBladeTopicName      = "/rune/fanblade";      /**< 发布识别到的扇叶*/
    std::string PubImgTopicName_debug_raw = "/rune/debug/raw_img"; /**< 接收的原图*/
    std::string PubImgTopicName_debug_bin = "/rune/debug/bin_img"; /**< 二值化图*/
    std::string PubImgTopicName_debug_con = "/rune/debug/con_img"; /**< 轮廓图*/
    std::string PubImgTopicName_debug_rec = "/rune/debug/rec_img"; /**< 识别图*/
  };

  struct RosTopicChannels
  {
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_{nullptr};
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_{nullptr};
    rclcpp::Publisher<rune_sys_interfaces::msg::Fanblade>::SharedPtr fanblade_pub_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_pnp_x_pub_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_pnp_y_pub_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_pnp_z_pub_{nullptr};
    image_transport::Publisher debug_raw_img_pub_;
    image_transport::Publisher debug_bin_img_pub_;
    image_transport::Publisher debug_con_img_pub_;
    image_transport::Publisher debug_rec_img_pub_;

    ~RosTopicChannels()
    {
      debug_raw_img_pub_.shutdown();
      debug_bin_img_pub_.shutdown();
      debug_con_img_pub_.shutdown();
      debug_rec_img_pub_.shutdown();
    }
  };

  struct R
  {
    float radius_;
    double aspect_ratio_;
    cv::Rect2f R_Rect_;
    cv::Point2f center_;

    R() :
    radius_(0), aspect_ratio_(0), R_Rect_(cv::Rect(0, 0, 0, 0)), center_(std::move(cv::Point(0, 0)))
    {
    }
    ~R() {}
  };

  struct T
  {
    double aspect_ratio_;
    Statue statue_ = Statue::NO_MATCHING;
    cv::Point2f center_;
    std::array<cv::Point2f, 4> points_;
    cv::RotatedRect rotated_rect_;
  };

  struct Moon
  {
    double aspect_ratio_;
    Statue statue_ = Statue::NO_MATCHING;
    cv::Point2f center_;
    std::array<cv::Point2f, 4> points_;
    cv::RotatedRect rotated_rect_;
  };

  struct FanBlade
  {
    bool empty_    = true;
    cv::Point2f center_;    /**< Two-dimensional pixel coordinates*/
    cv::Point3f center_3D_; /**< Three-dimensional world coordinates in ros2 camera-frame*/
    cv::Mat t_vec_;         /**< opencv solvepnp*/
    cv::Mat r_vec_;         /**< opencv solvepnp*/
    T t_;
    Moon moon_;
    rclcpp::Time time_stamp_;
    FanbladeStatue fanblade_statue_ = FanbladeStatue::NO_MATCHING;
    std::array<cv::Point2f, 4> pnp_detection_points_2D_;
    std::array<cv::Point3f, 4> pnp_detection_points_3D_;
  };

  struct RuneParams
  {
    std::array<double, 7> R_Hu_min{0, -0.05, -0.05, -0.05, -0.05, -0.05, -0.05};
    std::array<double, 7> R_Hu_max{0.5, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05};
    std::array<double, 2> T_Hu_min{0.2, 0};
    std::array<double, 2> T_Hu_max{1, 0.5};
    std::array<double, 2> Moon_Hu_min{0.75, 0.4};
    std::array<double, 2> Moon_Hu_max{2, 3};
    double BinaryThres_Blue        = 0; /**< 适用蓝色能量机关二值化阈值*/
    double BinartThres_Red         = 0; /**< 适用红色能量机关二值化阈值*/
    double BinaryThres             = 0; /**< 平均二值化阈值*/
    int    MinWaterfallLightCount  = 0; /**< 最小流水灯数量*/
    double RuneRadius              = 0; /**< 能量机关半径（圆心到扇叶中心 mm）*/
    double RHeight                 = 0; /**< R型标高度*/
    double RMinArea                = 0; /**< R型灯最小中心面积*/
    double RMaxArea                = 0; /**< R型灯最大中心面积*/
    double RMinROF                 = 0; /**< R型灯最小填充率*/
    double RMaxROF                 = 0; /**< R型灯最大填充率*/
    double RMinAspectRatio         = 0; /**< R型灯最小宽高比*/
    double RMaxAspectRatio         = 0; /**< R型灯最大宽高比*/
    double TMinArea                = 0; /**< T型框最小面积*/
    double TMaxArea                = 0; /**< T型框最大面积*/
    double TMinAspectRatio         = 0; /**< T型框最小宽高比*/
    double TMaxAspectRatio         = 0; /**< T型框最大宽高比*/
    double TMinROF                 = 0; /**< T型框最小填充率*/
    double TMaxROF                 = 0; /**< T型框最大填充率*/
    double TWidth                  = 0; /**< T型框宽度（mm）*/
    double TLength                 = 0; /**< T型框长度（mm）*/
    double MoonWidth               = 0; /**< 月牙型框宽度（mm）*/
    double MoonHeight              = 0; /**< 月牙形框高度（mm）*/
    double Moon2RDist              = 0; /**< 月牙形框宽边到R框的距离（mm）*/
    double MoonMinArea             = 0; /**< 月牙形框最小面积*/
    double MoonMaxArea             = 0; /**< 月牙形框最大面积*/
    double MoonMinAspectRatio      = 0; /**< 月牙形框最小宽高比*/
    double MoonMaxAspectRatio      = 0; /**< 月牙形框最大宽高比*/
    double MoonMinROF              = 0; /**< 月牙形框最小填充率*/
    double MoonMaxROF              = 0; /**< 月牙形框最大填充率*/
    double FanbladeCenter2Ttop     = 0; /**< 扇叶中心到T型框上端的距离*/
    double FanbladeCenter2Moontop  = 0; /**< 扇叶中心到Moon型框下端的距离*/
    double FanBladeMinAspectRatio  = 0; /**< 扇叶最小宽高比*/
    double FanBladeMaxAspectRatio  = 0; /**< 扇叶最大宽高比*/
    double FanBlade2RRatio         = 0; /**< 扇叶圆心半径与R型灯半径之比*/
    double FanBladeCenter_Moon_T_1 = 0; /**< 扇叶中心在Moon和T中心连线上的比例1*/
    double FanBladeCenter_Moon_T_2 = 0; /**< 扇叶中心在Moon和T中心连线上的比例2*/
  };

  struct TimeCost
  {
    std::chrono::milliseconds ImgCallback_cost;
  };

  struct CameraInfo
  {
    cv::Mat camera_matrix_ = cv::Mat::ones(3, 3, CV_64FC1);
    std::vector<double> dist_coeffs_;
    size_t image_width_  = 1440;
    size_t image_height_ = 1080;
  };

  struct DebugParams
  {
    bool raw_img_        = false; /**< 是否显示接收到的原图*/
    bool bin_img_        = false; /**< 是否显示二值化后的灰度图*/
    bool con_img_        = false; /**< 是否显示轮廓图*/
    bool rec_img_        = true;  /**< 是否显示识别图*/
    bool record_rec_img_ = false; /**< 录制识别图*/
    bool show_pnp        = true;  /**< 是否显示pnp解算目标坐标轴*/
  };

private:
  const double IOU_thre_ = 0.5;

  bool debug_    = true;  /**< 总调试开关，只有将其开启后调试启动参数才有效*/
  bool finded_R_ = false; /**< 标记是否找到R，若未找到则无法进行下一步识别*/
  bool finded_fanblade_ = false; /**< 判断当前帧下是否查找到扇叶*/
  LightColor rune_color_;        /**< 能量机关颜色*/
  NodeStatus node_status_;
  std::shared_ptr<FanBlade> fanblade_ = std::make_shared<FanBlade>(); /**< 记录当前帧查找到的扇叶*/
  std::shared_ptr<FanBlade> last_fanblade_ = std::make_shared<FanBlade>(); /**< 上一次识别到的扇叶*/

  rclcpp::TimerBase::SharedPtr time_{nullptr};
  rclcpp::TimerBase::SharedPtr status_timer_{nullptr};

  std::unique_ptr<TimeCost> timecost_                   = std::make_unique<TimeCost>();
  std::unique_ptr<CameraInfo> camera_info_              = std::make_unique<CameraInfo>();
  std::unique_ptr<RuneParams> rune_params_              = std::make_unique<RuneParams>();
  std::unique_ptr<DebugParams> debug_params_            = std::make_unique<DebugParams>();
  std::unique_ptr<RosTopicName> ros_topic_name_         = std::make_unique<RosTopicName>();
  std::unique_ptr<RosTopicChannels> ros_topic_channels_ = std::make_unique<RosTopicChannels>();
  std::shared_ptr<std::array<cv::Mat, 3>> image_channels_ =
    std::make_shared<std::array<cv::Mat, 3>>();

  using Hierarchies = std::vector<cv::Vec4i>;
  using Contours    = std::vector<std::vector<cv::Point>>;
  using Rs          = std::vector<R>;
  using Ts          = std::vector<T>;
  using Moons       = std::vector<Moon>;

  std::shared_ptr<Hierarchies> hierarchy_    = std::make_shared<Hierarchies>();
  std::shared_ptr<Contours> contours_        = std::make_shared<Contours>();
  std::shared_ptr<Rs> R_                     = std::make_shared<Rs>();
  std::shared_ptr<Ts> Ts_                    = std::make_shared<Ts>();
  std::shared_ptr<Moons> moons_              = std::make_shared<Moons>();
  std::shared_ptr<cv::Mat> img_raw_          = std::make_shared<cv::Mat>();
  std::shared_ptr<cv::Mat> img_bin_          = std::make_shared<cv::Mat>();
  std::shared_ptr<cv::Mat> img_con_          = std::make_shared<cv::Mat>();
  std::shared_ptr<cv::Mat> img_rec_          = std::make_shared<cv::Mat>();
  std::shared_ptr<cv::VideoWriter> recorder_ = std::make_shared<cv::VideoWriter>();
  std::shared_ptr<SolvePose> solvepose_      = std::make_shared<SolvePose>();

  /**
   * @brief Image callback
   * 
   * @param img_msg 
   */
  void ImgCallback(const sensor_msgs::msg::Image::ConstSharedPtr & img_msg);

  /**
   * @brief camera-info callback
   * 
   * @param camera_info_msg 
   */
  void CameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg);

  /**
   * @brief declare params
   */
  void DeclareParams();

  /**
   * @brief update params
   */
  void UpdateParams();

  /**
   * @brief update node status
   */
  void UpdateNodeStatus();

  /**
   * @brief The image is preprocessed
   * 
   * @param img original image
   */
  void Preprocess(const std::shared_ptr<cv::Mat> & rgb_img);

  /**
   * @brief It is used to separate the large fan blade flow lamp and the center R frame to avoid the connection between them affecting the contour search
   * 
   * @param img the binarized image
   * @return cv::Mat separated image
   */
  void Separate(const std::shared_ptr<cv::Mat> & img);

  /**
   * @brief find image contours
   * 
   * @param img the binarized image
   */
  void FindContours(const std::shared_ptr<cv::Mat> & img);

  /**
   * @brief Look for the central R sign, as the central recognition point of the whole symbol, and return whether found, not found, can not be predicted
   * 
   * @return bool true：finded  false：dont finded
   */
  bool FindR();

  /**
   * @brief judge the energy organ color
   * 
   * @param image_channels rgb channels image
   * @param rect ROI area
   * @return LightColor judged color
   */
  LightColor JudgeColor(const std::array<cv::Mat, 3> image_channels, const cv::Rect2f & rect);

  /**
   * @brief find T
   */
  void FindT();

  /**
   * @brief find Moon
   */
  void FindMoon();

  /**
   * @brief find fan blade
   */
  bool FindFanBlade();

  /**
   * @brief Get the Angle of two points relative to the center point
   */
  double getAngle(const cv::Point2f & center, const cv::Point2f & p1, const cv::Point2f & p2);

  template <typename T>
  double square(const T & p) const
  {
    return p * p;
  }

  template <typename T>
  double dist2D(const T & p1, const T & p2) const
  {
    return std::sqrt(square(p1.x - p2.x) + square(p1.y - p2.y));
  }

  /**
   * @brief val < 0 -> CW (p1 to p2)
   *        val > 0 -> CCW (p1 to p2)
   *        val = 0 -> collineation
   */
  template <typename T>
  double crossProduct(const T & p1, const T &p2) const
  {
    return p1.x * p2.y - p1.y * p2.x;
  }
};
}  // namespace rune

#endif  // RECOGNITION_NODE_HPP_
