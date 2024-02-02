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
#include <unordered_map>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <image_transport/publisher.hpp>

#include "autoaim_sys_interfaces/msg/armor.hpp"
#include "autoaim_sys_interfaces/msg/armors.hpp"
#include "autoaim_sys_interfaces/msg/debug_expense.hpp"

// OpenCV
#include "apriltag_package/SolvePose.hpp"


#include <apriltag/apriltag.h>
#include <apriltag/tagStandard41h12.h>

// clang-format on
namespace rm
{
class AprilTagNode : public rclcpp::Node
{
private:
  // 相机参数
  struct CameraInfo
  {
    cv::Mat camera_matrix = cv::Mat::ones(3, 3, CV_64FC1);
    std::vector<double> dist_coeffs;
    size_t image_width  = 1440;
    size_t image_height = 1280;
  };
  using ImageChannels = std::array<cv::Mat, 3>; // 通道图
#define MAKE_CONST_SHARED(type, name) const std::shared_ptr<type> name = std::make_shared<type>()
#define DEFINE_SHARED(type, name) std::shared_ptr<type> name
  // 定义话题名
  std::string sub_image_topic_name_                  = "/camera/back/capture";
  std::string sub_camera_info_topic_name_            = "/camera/back/camera_info";
  std::string pub_armors_topic_name_                 = "/autoaim/armors";
  std::string pub_debug_src_topic_name_              = "/debug/src_image";
  std::string pub_debug_rec_topic_name_              = "/debug/rec_image";
  std::string pub_debug_classifier_input_topic_name_ = "/debug/classifier_input_image";
  std::string pub_debug_expense_topic_name_          = "/debug/expense";
  CameraInfo   camera_info_   {};                           /**< 相机参数 */
  bool         debug_       = false;                        /**< 调试模式 */
  MAKE_CONST_SHARED   (cv::Mat,         src_image_);        /**< 原图 */
  MAKE_CONST_SHARED   (ImageChannels,   channel_imgs_);     /**< 通道图 */
  MAKE_CONST_SHARED   (cv::Mat,         gray_img_);         /**< 灰度图 */
  MAKE_CONST_SHARED   (cv::Mat,         binary_img_);       /**< 二值图 */
  MAKE_CONST_SHARED   (SolvePose,       solve_);            /**< 姿态解算器 */
  MAKE_CONST_SHARED   (cv::Mat,         debug_img_);        /**< 调试照片 */
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr                sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr           sub_camera_info_;

  rclcpp::Publisher<autoaim_sys_interfaces::msg::Armors>::SharedPtr       pub_armors_;

  rclcpp::TimerBase::SharedPtr                                            time_;
  image_transport::Publisher                                              debug_src_image_pub_;
  image_transport::Publisher                                              debug_rec_image_pub_;
  image_transport::Publisher                                              debug_classifier_input_pub_;

  apriltag_family_t *tf = nullptr;
  apriltag_detector_t *td = nullptr;
#undef MAKE_CONST_SHARED
#undef DEFINE_SHARED
public:
  explicit AprilTagNode(const rclcpp::NodeOptions & options)
    : Node("apriltag_node", options)
  {
    // Subscription image messages.
    RCLCPP_INFO(this->get_logger(), "Create subscription and publisher...");
    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
      sub_image_topic_name_, rclcpp::SensorDataQoS(),
      std::bind(&AprilTagNode::imageCallback, this, std::placeholders::_1));
    // Subscription camera_info_ messages.
    sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      sub_camera_info_topic_name_, rclcpp::SensorDataQoS(),
      std::bind(&AprilTagNode::cameraInfoCallback, this, std::placeholders::_1));
    // Publish armors messages.
    debug_src_image_pub_        = image_transport::create_publisher(this, pub_debug_src_topic_name_);
    pub_armors_ =
      this->create_publisher<autoaim_sys_interfaces::msg::Armors>(
        pub_armors_topic_name_, 10);

    tf = tagStandard41h12_create();
    td = apriltag_detector_create();
    apriltag_detector_add_family(td, tf);

    td->quad_decimate = 2.0;
    td->quad_sigma = 0.0;
    td->nthreads = 1;
    td->debug = false;
    td->refine_edges = true;
  }
  ~AprilTagNode() override
  {
    apriltag_detector_destroy(td);
    tagStandard41h12_destroy(tf);
  }

  /**
     * @brief 图像回调函数
     * @param image_msg 图像消息
     */
  void
  imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & image_msg)
  {
    // 将 ROS2 sensor_msgs::msg::Image message 转换为 cv::Mat
    *src_image_ = cv_bridge::toCvShare(image_msg, "bgr8")->image;

    if (UNLIKELY(src_image_->empty()))
    {
      RCLCPP_ERROR(this->get_logger(), "image is empty!");
      return;
    }

    // rec
    cv::cvtColor(*src_image_, *gray_img_, cv::COLOR_BGR2GRAY);
    // Make an image_u8_t header for the Mat data
    image_u8_t im = {gray_img_->cols, gray_img_->rows, gray_img_->cols, gray_img_->data};

    zarray_t *detections = apriltag_detector_detect(td, &im);

    // Publish armors
    autoaim_sys_interfaces::msg::Armors armors_msg;
    armors_msg.header.stamp    = image_msg->header.stamp;
    armors_msg.header.frame_id = "camera_frame";

    for (int i = 0; i < zarray_size(detections); i++)
    {
      apriltag_detection_t *det;
      zarray_get(detections, i, &det);

      const float l = 55;
      std::array<cv::Point3f, 4> object =
        {cv::Point3f(-l/2, l/2, 0),
         cv::Point3f(l/2, l/2, 0),
         cv::Point3f(l/2, -l/2, 0),
         cv::Point3f(-l/2, -l/2, 0)};

      std::array<cv::Point2f, 4> image =
        {cv::Point2f(det->p[0][0], det->p[0][1]),
         cv::Point2f(det->p[1][0], det->p[1][1]),
         cv::Point2f(det->p[2][0], det->p[2][1]),
         cv::Point2f(det->p[3][0], det->p[3][1])};

      cv::Mat r_vec;
      cv::Mat t_vec;
      solve_->solvePnP(object, image, r_vec, t_vec);

      cv::Mat rot_mat;
      cv::Rodrigues(r_vec, rot_mat);

      const tf2::Matrix3x3 tf2_rot_mat(
        rot_mat.at<double>(0, 0), rot_mat.at<double>(0, 1), rot_mat.at<double>(0, 2),
        rot_mat.at<double>(1, 0), rot_mat.at<double>(1, 1), rot_mat.at<double>(1, 2),
        rot_mat.at<double>(2, 0), rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2));
      tf2::Quaternion tf2_quaternion;
      tf2_rot_mat.getRotation(tf2_quaternion);

      autoaim_sys_interfaces::msg::Armor armor_msg;
      armor_msg.label            = "Base";
      armor_msg.size             = "Small";
      armor_msg.pose.position.x  = t_vec.at<double>(2);
      armor_msg.pose.position.y  = -t_vec.at<double>(0);
      armor_msg.pose.position.z  = t_vec.at<double>(1);
      armor_msg.pose.orientation = tf2::toMsg(tf2_quaternion);
      armors_msg.armors.emplace_back(armor_msg);

      cv::line(*src_image_, cv::Point(det->p[0][0], det->p[0][1]),
               cv::Point(det->p[1][0], det->p[1][1]), cv::Scalar(0, 0xff, 0), 2);
      cv::line(*src_image_, cv::Point(det->p[0][0], det->p[0][1]),
               cv::Point(det->p[3][0], det->p[3][1]), cv::Scalar(0, 0, 0xff), 2);
      cv::line(*src_image_, cv::Point(det->p[1][0], det->p[1][1]),
               cv::Point(det->p[2][0], det->p[2][1]), cv::Scalar(0xff, 0, 0), 2);
      cv::line(*src_image_, cv::Point(det->p[2][0], det->p[2][1]),
               cv::Point(det->p[3][0], det->p[3][1]), cv::Scalar(0xff, 0, 0), 2);
      cv::drawFrameAxes(*src_image_, camera_info_.camera_matrix, camera_info_.dist_coeffs, r_vec, t_vec, 50, 10);
    }
    apriltag_detections_destroy(detections);
//    if (UNLIKELY(armors_->empty())) return;
    debug_src_image_pub_.publish(cv_bridge::CvImage(image_msg->header, "bgr8", *src_image_).toImageMsg());
    if (armors_msg.armors.empty()) return;
    pub_armors_->publish(armors_msg);
  }

  void cameraInfoCallback(
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg)
  {
    // 从相机节点更新相机参数
    camera_info_.camera_matrix.at<double>(0, 0) = camera_info_msg->k[0];
    camera_info_.camera_matrix.at<double>(0, 1) = camera_info_msg->k[1];
    camera_info_.camera_matrix.at<double>(0, 2) = camera_info_msg->k[2];
    camera_info_.camera_matrix.at<double>(1, 0) = camera_info_msg->k[3];
    camera_info_.camera_matrix.at<double>(1, 1) = camera_info_msg->k[4];
    camera_info_.camera_matrix.at<double>(1, 2) = camera_info_msg->k[5];
    camera_info_.camera_matrix.at<double>(2, 0) = camera_info_msg->k[6];
    camera_info_.camera_matrix.at<double>(2, 1) = camera_info_msg->k[7];
    camera_info_.camera_matrix.at<double>(2, 2) = camera_info_msg->k[8];
    camera_info_.dist_coeffs  = camera_info_msg->d;
    solve_->update(camera_info_.camera_matrix, camera_info_.dist_coeffs);
    camera_info_.image_height = camera_info_msg->height;
    camera_info_.image_width  = camera_info_msg->width;
  }
};
}


#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::AprilTagNode)
