
#ifndef BA_SOLVER__BA_SOLVER_NODE_HPP_
#define BA_SOLVER__BA_SOLVER_NODE_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

// C+
#include <cstdint>
#include <cstddef>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <unordered_map>
#include <algorithm>
#include <ranges>
#include <queue>
#include <chrono>
#include <random>
#include <tuple>

// Eigen
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <opencv2/core.hpp>

// ROS2 .h
#include <rclcpp/rclcpp.hpp>
#include <message_filters/subscriber.h>
#include <tf2/convert.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include "autoaim_sys_interfaces/msg/units.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"


//project
#include "ba_solver/ulits.hpp"
#include "ba_solver/pnp_solver.hpp"
#include "ba_solver/graph_optimizer.hpp"

namespace rm
{
namespace basolver
{
class BaSolver : public rclcpp::Node
{
private:
  
  struct CameraInfo
  {
    cv::Mat camera_matrix = cv::Mat::ones(3, 3, CV_64FC1);
    std::vector<double> dist_coeffs;
    size_t image_width  = 1440;
    size_t image_height = 1280;
  };

  struct EulerAngle
  {
    double roll;
    double pitch;
    double yaw;
  };

  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg);
  void sortPnPResult(const autoaim_sys_interfaces::msg::Armor &camera_armor,std::vector<cv::Mat> &rvecs,std::vector<cv::Mat> &tvecs) const;
  static Eigen::Vector3d rotationMatrixToRPY(const Eigen::Matrix3d &R);

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr               sub_camera_info_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr            pub_odom_units_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr            pub_camera_units_optimized_;
  std::shared_ptr<tf2_ros::Buffer>                                            tf2_buffer_{nullptr};
  std::shared_ptr<tf2_ros::TransformListener>                                 tf2_listener_{nullptr};
  message_filters::Subscriber<autoaim_sys_interfaces::msg::Units>             units_sub_{};
  std::shared_ptr<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Units>> tf2_filter_{nullptr};
  std::unique_ptr<PnPSolver> pnp_solver_;
  Eigen::Matrix3d camera_to_imu_;

  std::string source_frame_;
  std::string target_frame_;
  CameraInfo   camera_info_   {};                           /**< 相机参数 */
  std::string sub_camera_info_topic_name_            = "/camera/front/camera_info";

  Eigen::Matrix3d R_camera_gimbal;
public:
  explicit BaSolver(const rclcpp::NodeOptions& options);
  ~BaSolver() = default;

  inline EulerAngle Quaterniond2EulerAngle(const geometry_msgs::msg::Quaternion& q)
  {
    // Get armor yaw
    tf2::Quaternion tf_q;
    tf2::fromMsg(q, tf_q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
    return {roll, pitch, yaw};
  }
  void unitsCallback(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units);
  void declareParams();
  void loadParams();
};
}
}
#endif