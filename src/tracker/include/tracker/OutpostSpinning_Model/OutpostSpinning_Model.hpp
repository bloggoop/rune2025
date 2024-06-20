#ifndef OUTPOST_MODEL_TRACKER_HPP
#define OUTPOST_MODEL_TRACKER_HPP
//滤波器
#include "tracker/OutpostSpinning_Model/outpost_model_noz.hpp"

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

#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

namespace rm
{
namespace tracker
{
class OutpostSpinning_Model : public rclcpp::Node
{
  enum class TargetStatus
  {
    LOST,
    TRACK
  };
  struct Outpost_tracker
  {
    using State = Eigen::Matrix<double, N_State ,1>;
    using Measure = Eigen::Matrix<double, N_Measure ,1>;
    using Noise_State = Eigen::Matrix<double, N_Measure ,1>;
    using Noise_Measure = Eigen::Matrix<double, N_Measure ,1>;
    rclcpp::Time       stamp;
    TargetStatus       target_status = TargetStatus::LOST;
    std::string        unit_type;
    std::string        armor_size;
    std::string        armor_label;
    std::shared_ptr<Outpost_Model::EKF>  ekf;
    double             last_yaw = 0;
    double             hold_yaw = 0;

    int armor_id = 0;
    size_t spinning_count = 0;
    size_t switch_count = 0;
    int error_armor_count = 0;
  };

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

  struct EulerAngle
  {
    double roll;
    double pitch;
    double yaw;
  };

private:
  // Set topic names
  std::string PubOdomUnits_topicname_        = "/tracker/outpost_spinning_model/odom_units";
  std::string PubOdomTrackedUnits_topicname_ = "/tracker/outpost_spinning_model/odom_tracked_units";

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
  //订阅&发布
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr        pub_odom_units_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr pub_odom_tracked_units_;
  // Debug
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_yaw_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_id_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_pitch_;
  // TF2
  std::shared_ptr<tf2_ros::Buffer>                                            tf2_buffer_{nullptr};
  std::shared_ptr<tf2_ros::TransformListener>                                 tf2_listener_{nullptr};
  message_filters::Subscriber<autoaim_sys_interfaces::msg::Units>             units_sub_{};
  std::shared_ptr<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Units>> tf2_filter_{nullptr};

  rclcpp::Time last_check_tracked_time_;
  
  rclcpp::Time spinning_check_{};
  // Params
  int flag=0;
  Outpost_tracker outpost_tracker_;
  bool debug_ = true;
  rclcpp::Time        last_filter_time_stamp_;
  Outpost_tracker::State filter_state_;


  public:
  explicit OutpostSpinning_Model(const rclcpp::NodeOptions & options);
  ~OutpostSpinning_Model() = default;
  void unitsCallback
  (const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units, 
  const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& odom_units,
  const geometry_msgs::msg::TransformStamped::ConstSharedPtr& camera2odom_transform);

  inline EulerAngle Quaterniond2EulerAngle(const geometry_msgs::msg::Quaternion& q)
  {
      // Get armor yaw
      tf2::Quaternion tf_q;
      tf2::fromMsg(q, tf_q);
      double roll, pitch, yaw;
      tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
      return {roll, pitch, yaw};
  }
  double std_rad(double angle)
  {
    const double res = std::fmod(angle + M_PI, 2*M_PI);
    return res + ((res <= 0.0) ? M_PI : -M_PI);
  }
  double angle_process(double input, double theta)
  {
    if (std::abs(std_rad(input - theta)) < M_PI/3.0)
    {
      return input;
    }
    if (std::abs(std_rad(input + M_PI/3*2 - theta)) < M_PI/3.0)
    {
      return input + M_PI/3*2;
    }

    return input - M_PI/3*2;
  }
  void declareParams();
  void paramsUpdater();
  void checkParams();
};
}
}
#endif