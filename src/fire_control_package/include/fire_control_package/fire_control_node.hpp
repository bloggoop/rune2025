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
#include <cmath>
// clang-format on

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <rclcpp/parameter.hpp>

#include "autoaim_sys_interfaces/msg/serial_data.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "drivers_interfaces/msg/serial_data.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// TF2
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include "tf2_ros/transform_listener.h"

// Protocol
#include "fire_control_package/protocol.hpp"

// Bullet Solve
#include "fire_control_package/bullet_solve.hpp"


namespace rm
{
class FireControlNode : public rclcpp::Node
{
  struct EulerAngle
  {
    double roll;
    double pitch;
    double yaw;
  };
  enum class ArmorSize
  {
    SMALL, BIG
  };
  enum AutoAimMode : uint8_t
  {
    NORMAL_MODE = 0x00,
    AUTO_AIM_MODE = 0x01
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
    enum ShootFrequency : int8_t
    {
      BASE_SHOOT_FREQ = 18,
      LOW_SHOOT_FREQ = 3,
      MEDIUM_SHOOT_FREQ = 6,
      MAX_SHOOT_FREQ = 10
    };

    struct ShootEvaluationParams
    {
      const double max_bullet_flight_time = 0.35; // 最大弹丸飞行时间,超过此值则认为难以击中不进行射击
      const double safe_bullet_flight_time = 0.15; // 安全弹丸飞行时间,低于此值则认为有极高命中率
      const double shoot_delay_time = 0.05; // 发弹延迟时间
    } shoot_evaluation_params_;
public:
  explicit FireControlNode(const rclcpp::NodeOptions & options);

private:
  // Fuck FUck fuCk
  double center_x;
  double center_y;
  double center_z;
  double r1;
  double r2;
  double theta;
  double dtheta;



  rclcpp::CallbackGroup::SharedPtr send_serial_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedUnits>::SharedPtr sub_tracker_units_;
//  rclcpp::Publisher<autoaim_sys_interfaces::msg::SerialData>::SharedPtr pub_serial_data_;
  rclcpp::Publisher<drivers_interfaces::msg::SerialData>::SharedPtr send_serial_data_;
  rclcpp::TimerBase::SharedPtr control_gimbal_timer_;

  autoaim_sys_interfaces::msg::TrackedUnits::SharedPtr units_state_ = std::make_shared<autoaim_sys_interfaces::msg::TrackedUnits>();
  std::shared_ptr<BulletSolve> bullet_solve_ = std::make_shared<BulletSolve>();

  void tracked_unitsCallback(const autoaim_sys_interfaces::msg::TrackedUnits::ConstSharedPtr & units);
  void controlGimbalCallback();

  EulerAngle getGimbalEulerAngle();
  EulerAngle Quaterniond2EulerAngle(const Eigen::Quaterniond& q);
  int shootEvaluate(double armor_distance, double bullet_fly_time, const EulerAngle& shoot_euler_angle, ArmorSize armor_size);
  double getGimbalDist(const autoaim_sys_interfaces::msg::TrackedUnit& tracked_unit);
  double getGimbalForwardDist(const autoaim_sys_interfaces::msg::TrackedUnit& tracked_unit);

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_yaw_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_pitch_;

  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_{nullptr};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf2_static_broadcaster_;

  // Unit
  autoaim_sys_interfaces::msg::TrackedUnit::SharedPtr aim_tracked_unit_;

  // ID Lock
  int id_lock = -1;
  rclcpp::Time id_lock_stamp = this->now();

  std::string autoaim_mode = "normal";

  constexpr inline double rad2deg(double rad)
  {
    return rad / M_PI * 180.0;
  }
  constexpr inline double deg2rad(double deg)
  {
    return deg / 180.0 * M_PI;
  }
};
}

#endif //FIRE_CONTROL_PACKAGE__FIRE_CONTROL_NODE_HPP_
