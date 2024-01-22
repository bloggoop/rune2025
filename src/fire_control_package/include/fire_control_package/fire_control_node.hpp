/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2024-00-19 22:36:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @FilePath: src/fire_control_package/include/fire_control_package/fire_control_node.hpp
 * @Description: Fire Control Node.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef FIRE_CONTROL_PACKAGE__FIRE_CONTROL_NODE_HPP_
#define FIRE_CONTROL_PACKAGE__FIRE_CONTROL_NODE_HPP_

// ROS2 .h

// clang-format off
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
// clang-format on

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

// ROS2
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <std_msgs/msg/float64.hpp>

#include "autoaim_sys_interfaces/msg/serial_data.hpp"
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"


namespace rm
{
class FireControlNode : public rclcpp::Node
{
public:
  explicit FireControlNode(const rclcpp::NodeOptions & options);

private:
  rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr sub_tracker_units_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::SerialData>::SharedPtr pub_serial_data_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex sync_mutex_;
  autoaim_sys_interfaces::msg::Units units_;
  void syncStates(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr & units);

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_yaw_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_pitch_;

  void controlGimbal();

};
}

#endif //FIRE_CONTROL_PACKAGE__FIRE_CONTROL_NODE_HPP_
