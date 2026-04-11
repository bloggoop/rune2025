#pragma once
#include <iostream>
#include <memory>
#include <string>

//ros2
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cv_bridge/cv_bridge.h>
#include "rune_sys_interfaces/msg/fanblade.hpp"

//openvino_rune
#include "OpenVINO/OpenVINO_rune.hpp"
#include "OpenVINO/Find_R.hpp"
#include "OpenVINO/solvepose.hpp"

namespace rune{
  static constexpr int NUM_FANBLADE = 5; /**< 扇叶数量*/

  class OpenVINO_node : public rclcpp::Node
  {
  public:
    std::unique_ptr<OpenVINO_rune> openvino_engine_target_; 
    std::unique_ptr<RDetecter>     r_detecter_;
    // std::unique_ptr<OpenVINO_rune> openvino_engine_target_small;
    // std::unique_ptr<OpenVINO_rune> openvino_engine_target_big;  

    /**
    * @brief 节点状态
    */
    enum class NodeStatus {
      ON_DEACTIVATE = 0, /**< 停用*/
      ON_ACTIVATE   = 1  /**< 激活*/
    };

    //TODO: 加入识别判断
    struct FanBlade
    {
      cv::Point2f center_;    /**< Two-dimensional pixel coordinates*/
      cv::Point3f center_3D_; /**< Three-dimensional world coordinates in ros2 camera-frame*/
      rclcpp::Time time_stamp_;
      std::array<cv::Point2f, NUM_KEYPOINTS> pnp_detection_points_2D_;
      std::array<cv::Point3f, NUM_KEYPOINTS> pnp_detection_points_3D_;

      cv::Mat t_vec_;          /**< Translation vector*/
      cv::Mat r_vec_;          /**< Rotation vector*/
    };

    struct RosSubTopic {
      std::string raw_img_topic_ = "/camera/front/capture";
      std::string camera_info_topic_ = "/camera/front/camera_info";
    };

    struct RosPubTopic {
      std::string raw_img_topic = "/rune/debug/raw_img";
      std::string rec_info_topic_ = "/rune/openvino/rec_info";
      std::string rec_img_topic_ = "/rune/debug/rec_img";
      std::string debug_dif_angle_topic_ = "/rune/openvino/debug/dif_angle";
    };

    struct RosSubChannels {
      rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
      rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
      rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pre_ready_sub_;
    };

    struct RosPubChannels {
      rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_pnp_x_pub_ {nullptr};
      rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_pnp_y_pub_ {nullptr};
      rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_pnp_z_pub_ {nullptr};
      rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_dif_angle_ {nullptr};
      rclcpp::Publisher<rune_sys_interfaces::msg::Fanblade>::SharedPtr fanblade_pub_ {nullptr};
      rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_now_angle_pub_ {nullptr};
      image_transport::Publisher debug_raw_img_pub_;
      image_transport::Publisher debug_rec_img_pub_;
    };

    struct Params{
      double RuneRadius = 700;
      double RHeight = 0.1;
    };

    struct DebugParams
    {
      bool raw_img_        = false; /**< 是否显示接收到的原图*/
      bool rec_img_        = true;  /**< 是否显示识别图*/
      bool record_rec_img_ = false; /**< 录制识别图*/
      bool show_pnp        = true;  /**< 是否显示pnp解算目标坐标轴*/
      bool show_err_contours_ = false;  /**< 是否显示错误轮廓*/
    };

    struct CameraInfo
    {
      cv::Mat camera_matrix_ = cv::Mat::ones(3, 3, CV_64FC1);
      std::vector<double> dist_coeffs_;
      size_t image_width_  = 1440;
      size_t image_height_ = 1080;
    };

    struct Timecost 
    {
      int ImgCallback_cost;
      int FPS = 0;
    };

    OpenVINO_node(const rclcpp::NodeOptions & options);
    ~OpenVINO_node() noexcept;

    void ImgCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg);

    void CameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg);

    void preReadyCallback(const std_msgs::msg::Bool::ConstSharedPtr msg);

    void declareParams();

    void updateParams();

    void updateNodeStatus();

    void showFps();

    bool updateRecInfo(std::array<std::vector<PosePoints>, NUM_CLASS>& points_info);

    void judgeRotation(double angle);

  private:
    bool debug_ = true; /**< 总调试开关 */
    bool showfps_=true; /**< 显示帧率开关 */
    std::string rune_status_str_ = "normal"; /**< 节点状态字符串 */
    bool pre_ready_ = false; /**< 预测准备状态 */
    // std::string R_model_path_ = ament_index_cpp::get_package_share_directory("rune") + "models/R.onnx";
    // std::string target_model_path_small = ament_index_cpp::get_package_share_directory("rune") + "/models/1113nano.onnx";
    // std::string target_model_path_big = ament_index_cpp::get_package_share_directory("rune") + "/models/best.onnx";
    std::string target_model_path_ = ament_index_cpp::get_package_share_directory("rune") + "/models/314.onnx";
    NodeStatus node_status_ = NodeStatus::ON_DEACTIVATE; /**< 节点状态 */
    rune::PosePoints last_targets_info;
    rclcpp::TimerBase::SharedPtr time_ {nullptr};
    rclcpp::TimerBase::SharedPtr status_timer_{nullptr};
    rclcpp::TimerBase::SharedPtr fps_timer_{nullptr};

    bool is_first_frame_ = true;
    rune::RuneRotationStatue rune_rotation_statue_ = RuneRotationStatue::NONE;
    rune::RuneRotationStatue last_rune_rotation_statue_ = RuneRotationStatue::NONE;
    int check_rotation_count_ = 0;
    int error_rotation_count_ = 0;
    int rotation_frame_count_ = 0;
    Eigen::Vector2f last_5_fanblade_0_vec_;
    std::deque<Eigen::Vector2f> last_fanblade_0_vecs_;
    Eigen::Vector2f last_5_fanblade_vec_;
    Eigen::Vector2f last_fanblade_0_vec_;
    int fanblade_0_class_ = 0;
    int fanblade_0_id_ = 0;
    float xchange=10 ;
    float ychange=10 ;

    double last_fanblade_0_angle_ = 0;

    std::shared_ptr<std::array<Eigen::Vector2f, NUM_FANBLADE>> rec_vecs_; //存储识别到的五个叶片
    std::shared_ptr<FanBlade> fanblade_ = std::make_shared<FanBlade>(); /**< 记录当前帧查找到的扇叶*/
    std::shared_ptr<FanBlade> fanblade_0_ = std::make_shared<FanBlade>(); /**< 初始识别到的扇叶*/
    std::shared_ptr<FanBlade> last_fanblade_ = std::make_shared<FanBlade>(); /**< 上一次识别到的扇叶*/

    std::unique_ptr <Timecost> timecost_                = std::make_unique<Timecost>();
    std::unique_ptr <RosSubTopic> ros_sub_topic_        = std::make_unique<RosSubTopic>();
    std::unique_ptr <RosPubTopic> ros_pub_topic_        = std::make_unique<RosPubTopic>();
    std::unique_ptr <RosSubChannels> ros_sub_channels_  = std::make_unique<RosSubChannels>();
    std::unique_ptr <RosPubChannels> ros_pub_channels_  = std::make_unique<RosPubChannels>();
    std::unique_ptr <Params> rune_params_               = std::make_unique<Params>();
    std::unique_ptr <DebugParams> debug_params_         = std::make_unique<DebugParams>();
    std::unique_ptr <CameraInfo> camera_info_           = std::make_unique<CameraInfo>();

    std::shared_ptr<cv::Mat> img_raw_                 = std::make_shared<cv::Mat>();
    std::shared_ptr<cv::Mat> img_bin_                 = std::make_shared<cv::Mat>();
    std::shared_ptr<cv::Mat> img_rec_                 = std::make_shared<cv::Mat>();
    std::shared_ptr<SolvePose> solvepose_target_      = std::make_shared<SolvePose>();
    std::shared_ptr<SolvePose> solvepose_fanblade_0_  = std::make_shared<SolvePose>();
    std::shared_ptr<cv::VideoWriter> recorder_         = std::make_shared<cv::VideoWriter>();
    
  };
} // namespace rune