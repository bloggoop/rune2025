/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-04-10 11:00:00
* @FilePath: src/transform/include/transform/coordinate/coordinate.hpp
* @Description: Coordinate Transform Node.
*
* Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
*/

#ifndef TRANSFORM_COORDINATE_HPP_
#define TRANSFORM_COORDINATE_HPP_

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

#include "autoaim_sys_interfaces/msg/units.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"

namespace rm
{
namespace transform
{
class Coordinate : public rclcpp::Node
{
private:
  // Set topic names
  std::string SubCameraUnits_topicname_ = "/autoaim/camera/units";
  std::string PubOdomUnits_topicname_   = "/autoaim/odom/units";
  std::string PubCamera2Odom_topicname_ = "/autoaim/transform/camera2odom";
  std::string PubTimeMatchDebugYaw_topicname_ = "/autoaim/debug/odom/yaw";
  std::string PubTimeMatchDebugPitch_topicname_ = "/autoaim/debug/odom/pitch";

  // Publisher
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr pub_odom_units_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr pub_camera2odom_;

  // Debug for Time Match
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_time_match_yaw_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_time_match_pitch_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer>                                            tf2_buffer_{nullptr};
  std::shared_ptr<tf2_ros::TransformListener>                                 tf2_listener_{nullptr};
  message_filters::Subscriber<autoaim_sys_interfaces::msg::Units>             units_sub_{};
  std::shared_ptr<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Units>> tf2_filter_{nullptr};
public:
  explicit Coordinate(const rclcpp::NodeOptions& options);
  ~Coordinate() = default;

  void unitsCallback(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units);

  template <typename Scalar>
  constexpr inline Scalar rad2deg(Scalar rad) { return rad / M_PI * 180.0; }

  template <typename Scalar>
  constexpr inline Scalar deg2rad(Scalar deg) { return deg * M_PI / 180.0; }
};
} // namespace transform
} // namespace rm

#endif // TRANSFORM_COORDINATE_HPP_