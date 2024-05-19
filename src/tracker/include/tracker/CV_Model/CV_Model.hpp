/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-04-10 11:00:00
* @FilePath: src/tracker/include/tracker/CV_Model/CV_Model.hpp
* @Description: CV Model Tracker Node.
*
* Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
*/

#ifndef TRACKER_CV_MODEL_HPP_
#define TRACKER_CV_MODEL_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

// C++
#include <cstdint>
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

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

// ROS2 .h
#include <rclcpp/rclcpp.hpp>
#include <message_filters/subscriber.h>
#include <tf2/convert.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/cv_model_debug.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

// AdaptiveEKF
#include "tracker/CV_Model/LKF.hpp"

namespace rm
{
namespace tracker
{
class CV_Model : public rclcpp::Node
{
private:
  enum class TargetStatus
  {
    LOST,
    TRACK
  };
  struct UnitTracker
  {
    rclcpp::Time       stamp;
    TargetStatus       target_status = TargetStatus::LOST;
    std::string        unit_type;
    std::string        armor_size;
    std::string        armor_label;
    LKFSharePtr        lkf;
    double             last_yaw = 0;
    int error_armor_count = 0;
    int chi_square_error_count = 0;
  };

  std::array<UnitTracker, 8> unit_trackers_;
  
  struct EulerAngle
  {
    double roll;
    double pitch;
    double yaw;
  };
  
  const std::unordered_map<std::string, int> label_2_index_ =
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

  const std::unordered_map<std::string, std::function<double(void)>> chi_square_map_ =
  {
    {"Hero", [this]() { return this->get_parameter("cv_model_four_armor_chi_square_threshold").as_double(); }},
    {"Engineer", [this]() { return this->get_parameter("cv_model_four_armor_chi_square_threshold").as_double(); }},
    {"ODWInfantry", [this]() { return this->get_parameter("cv_model_four_armor_chi_square_threshold").as_double(); }},
    {"BalanceInfantry", [this]() { return this->get_parameter("cv_model_two_armor_chi_square_threshold").as_double(); }},
    {"Outpost", [this]() { return this->get_parameter("cv_model_three_armor_chi_square_threshold").as_double(); }},
    {"Sentry", [this]() { return this->get_parameter("cv_model_four_armor_chi_square_threshold").as_double(); }},
    {"BaseTop", [this]() { return this->get_parameter("cv_model_one_armor_chi_square_threshold").as_double(); }},
    {"BaseUnder", [this]() { return this->get_parameter("cv_model_one_armor_chi_square_threshold").as_double(); }},
  };

  bool debug_ = false;

  // Set topic names
  // std::string SubUnits_topicname_            = "/autoaim/odom/units";
  std::string PubOdomUnits_topicname_        = "/tracker/cv_model/odom_units";
  std::string PubOdomTrackedUnits_topicname_ = "/tracker/cv_model/odom_tracked_units";

  std::string SubCameraUnits_topicname_ = "/autoaim/camera/units";
  std::string SubOdomUnits_topicname_   = "/autoaim/odom/units";
  std::string SubCamera2Odom_topicname_ = "/autoaim/transform/camera2odom";


  // Sync
  using UnitsMsg = autoaim_sys_interfaces::msg::Units;
  message_filters::Subscriber<UnitsMsg> camera_units_sub_{};
  message_filters::Subscriber<UnitsMsg> odom_units_sub_{};
  message_filters::Subscriber<geometry_msgs::msg::TransformStamped> camera2odom_sub_{};
  using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<UnitsMsg, UnitsMsg, geometry_msgs::msg::TransformStamped>;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_{};

  // Subscriber
  rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr units_sub_;
  // Publisher
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr        pub_odom_units_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::TrackedUnits>::SharedPtr pub_odom_tracked_units_;
  // Debug
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_yaw_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_pitch_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_debug_armor_yaw_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::CvModelDebug>::SharedPtr pub_cv_model_debug_;

  // // TF2
  // std::shared_ptr<tf2_ros::Buffer>                                            tf2_buffer_{nullptr};
  // std::shared_ptr<tf2_ros::TransformListener>                                 tf2_listener_{nullptr};
  // message_filters::Subscriber<autoaim_sys_interfaces::msg::Units>             units_sub_{};
  // std::shared_ptr<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Units>> tf2_filter_{nullptr};

public:
  explicit CV_Model(const rclcpp::NodeOptions& options);
  ~CV_Model() = default;

  void unitsCallback
  (const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units, 
   const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& odom_units,
   const geometry_msgs::msg::TransformStamped::ConstSharedPtr& camera2odom_transform);

  // TODO: Check Function Quaterniond2EulerAngle
  inline EulerAngle Quaterniond2EulerAngle(const Eigen::Quaterniond& q)
  {
    const double roll = std::atan2(2.0*(q.w()*q.x() + q.y()*q.z()), 1.0 - 2.0*(q.x()*q.x() + q.y()*q.y()));
    const double pitch = std::asin(2.0*(q.w()*q.y() - q.x()*q.z()));
    const double yaw = -std::atan2(2.0*(q.w()*q.z() + q.x()*q.y()), 1.0 - 2.0*(q.y()*q.y() + q.z()*q.z()));
    return {roll, pitch, yaw};
  }
  inline EulerAngle Quaterniond2EulerAngle(const tf2::Quaternion& q)
  {
    const double roll = std::atan2(2.0*(q.w()*q.x() + q.y()*q.z()), 1.0 - 2.0*(q.x()*q.x() + q.y()*q.y()));
    const double pitch = std::asin(2.0*(q.w()*q.y() - q.x()*q.z()));
    const double yaw = -std::atan2(2.0*(q.w()*q.z() + q.x()*q.y()), 1.0 - 2.0*(q.y()*q.y() + q.z()*q.z()));
    return {roll, pitch, yaw};
  }
  inline EulerAngle Quaterniond2EulerAngle(const geometry_msgs::msg::Quaternion& q)
  {
    // roll (x-axis rotation)
    const double sinr_cosp = 2.0 * (q.w*q.x + q.y*q.z);
    const double cosr_cosp = 1.0 - 2.0 * (q.x*q.x + q.y*q.y);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    const double sinp = 2.0 * (q.w*q.y - q.z*q.x);
    double pitch;
    if (std::abs(sinp) >= 1)
    {
      pitch = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
    }
    else
    {
      pitch = std::asin(sinp);
    }

    // yaw (z-axis rotation)
    const double siny_cosp = 2.0 * (q.w*q.z + q.x*q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y*q.y + q.z*q.z);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);
    return {roll, pitch, yaw};
  }

  /**
   * @brief 从ROS2参数服务器定义参数
   */
  void declareParams();
   /**
   * @brief 从ROS2参数服务器更新参数
   */
  void paramsUpdater();
   /**
   * @brief 从ROS2参数服务器检查参数
   */
  void checkParams();

  /**
   * @brief 计算给定参数的平方值
   *
   * @tparam T 参数类型
   * @param t 给定参数
   * @return double 参数的平方值
   */
  template <typename T>
  constexpr inline double
  square(const T& t) const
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
  requires requires(T& t)
  { t.x; t.y; }
  constexpr inline double
  dist2D(const T& t1, const T& t2) const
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
  requires requires(T& t)
  { t.x; t.y; t.z; }
  constexpr inline double
  dist3D(const T& t1, const T& t2) const
  {
    return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y) + square(t1.z - t2.z));
  }

  /**
 * @brief 计算三维空间中两个点之间的欧几里德距离
 *
 * @tparam T 点的类型
 * @param t1 第一个点
 * @param t2 第二个点
 * @return double 两个点之间的欧几里德距离
 */
  template <typename A, typename B>
  requires requires(A& a, B& b)
  { a.x; a.y; a.z; b.x(); b.y(); b.z();}
  constexpr inline double
  dist3D(const A& a, const B& b) const
  {
    return std::sqrt(square(a.x - b.x()) + square(a.y - b.y()) + square(a.z - b.z()));
  }

  /**
 * @brief 计算三维空间中两个点之间的欧几里德距离
 *
 * @tparam T 点的类型
 * @param t1 第一个点
 * @param t2 第二个点
 * @return double 两个点之间的欧几里德距离
 */
  template <typename A, typename B>
  requires requires(A& a, B& b)
  { a.x(); a.y(); a.z(); b.x(); b.y(); b.z();}
  constexpr inline double
  dist3D(const A& a, const B& b) const
  {
    return std::sqrt(square(a.x() - b.x()) + square(a.y() - b.y()) + square(a.z() - b.z()));
  }
};
} // namespace tracker
} // namespace rm

#endif  // TRACKER_CV_MODEL_HPP_