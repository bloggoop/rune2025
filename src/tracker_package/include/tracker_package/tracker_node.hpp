/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-01-06 11:00:00
* @LastEditors: Vergissmeinnicht zjz0@outlook.com
* @LastEditTime: 2024-01-06 11:00:00
* @FilePath: src/tracker_package/include/tracker_package/tracker_node.hpp
* @Description: Tracker Node.
*
* Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
*/

#ifndef TRACKER_PACKAGE__TRACKER_NODE_HPP_
#define TRACKER_PACKAGE__TRACKER_NODE_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

// ROS2 .h
#include <message_filters/subscriber.h>
#include <tf2/convert.h>
#include <tf2_ros/transform_broadcaster.h>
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
#include <queue>
// clang-format on

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

// ROS2
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <std_msgs/msg/float64.hpp>

#include "autoaim_sys_interfaces/msg/armors.hpp"
#include "autoaim_sys_interfaces/msg/serial_data.hpp"
#include "autoaim_sys_interfaces/msg/tracker_debug.hpp"
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "drivers_interfaces/msg/serial_data.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "KalmanFilter/LKF/LinearKalmanFilter.hpp"
#include "tracker_package/CV_Model.hpp"

#include <chrono>
#include <iostream>
#include <random>

namespace rm
{
class TrackerNode : public rclcpp::Node
{
  using T                        = double;
  using State                    = CV_Model::State<T>;
  using SystemModel              = CV_Model::SystemModel<T>;
  using PositionMeasurement      = CV_Model::PositionMeasurement<T>;
  using PositionMeasurementModel = CV_Model::PositionMeasurementModel<T>;

  enum class TargetStatus
  {
    LOST,
    TRACK
  };

  struct ArmorTracker
  {
    TargetStatus                              target_status = TargetStatus::TRACK;
    rclcpp::Time                              time_stamp;
    std::string                               label;
    std::string                               size;
    geometry_msgs::msg::Pose                  camera_frame_pose;
    geometry_msgs::msg::Pose                  odom_frame_pose;
    std::shared_ptr<SystemModel>              system_model;
    std::shared_ptr<PositionMeasurementModel> position_measurement_model;
    std::shared_ptr<KalmanFilter::LinearKalmanFilter<State>> lkf;
    ArmorTracker
    (const State                                           & initial_x,
     const SystemModel::SystemModelNoise                   & system_model_noise,
     const PositionMeasurementModel::MeasurementModelNoise & measurement_model_noise)
    {
      system_model               = std::make_shared<SystemModel>(system_model_noise);
      position_measurement_model = std::make_shared<PositionMeasurementModel>(measurement_model_noise);
      lkf                        = std::make_shared<KalmanFilter::LinearKalmanFilter<State>>();
      lkf->init(initial_x);
      KalmanFilter::SquareMatrix<T, 6> initial_P;
      initial_P <<
          1e-3, 0,    0,    0,    0,    0,
          0,    1e-1, 0,    0,    0,    0,
          0,    0,    1e-3, 0,    0,    0,
          0,    0,    0,    1e-1, 0,    0,
          0,    0,    0,    0,    1e-3, 0,
          0,    0,    0,    0,    0,    1e-1;
      lkf->setCovariance(initial_P);
      KalmanFilter::SquareMatrix<T, 6> initial_Q;
      initial_Q <<
        1e-7, 0,    0,    0,    0,    0,
        0,    5e-4, 0,    0,    0,    0,
        0,    0,    1e-7, 0,    0,    0,
        0,    0,    0,    5e-4, 0,    0,
        0,    0,    0,    0,    1e-7, 0,
        0,    0,    0,    0,    0,    5e-4;
      system_model->setCovariance(initial_Q);
    }
  };

  // 1-英雄 Hero
  // 2-工程 Engineer
  // 全向轮步兵
  // 平衡步兵
  // 哨兵
  // 前哨站
  // 基地

  struct Unit
  {
    TargetStatus       target_status = TargetStatus::LOST;
    std::string        unit_type;
    std::deque<ArmorTracker> armor_trackers;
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

  struct FilterParams
  {
    SystemModel::SystemModelNoise system_model_noise{};
    PositionMeasurementModel::MeasurementModelNoise measurement_model_noise{};
  };

private:
  bool debug_ = false;
  FilterParams filter_params_{};
  std::array<Unit, 8> units_;
  rclcpp::Time        last_filter_time_stamp_;
  State               filter_state_;


  // 设置话题名
  const std::string kSubArmors_topicname_    = "/autoaim/armors";
  const std::string PubOdomArmors_topicname_ = "/tracker/armors";
  const std::string kDebug_KLF_dt_topicname_ = "/debug/KLF_dt";

  // 订阅
  rclcpp::Subscription<autoaim_sys_interfaces::msg::SerialData>::SharedPtr sub_pose_;
  // 发布
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Armors>::SharedPtr       pub_odom_armors_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::TrackerDebug>::SharedPtr pub_tracker_debug_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr        pub_odom_units_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer>                                             tf2_buffer_{nullptr};
  std::shared_ptr<tf2_ros::TransformListener>                                  tf2_listener_{nullptr};
  message_filters::Subscriber<autoaim_sys_interfaces::msg::Armors>             armor_sub_{};
  std::shared_ptr<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Armors>> tf2_filter_{nullptr};

  // Serial-TF2
  rclcpp::CallbackGroup::SharedPtr tf2_publish_group = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  // Debug Marker
  visualization_msgs::msg::Marker small_armor_marker_;
  visualization_msgs::msg::Marker big_armor_marker_;
  visualization_msgs::msg::Marker point_marker_;
  visualization_msgs::msg::Marker velocity_marker_;
  visualization_msgs::msg::Marker type_text_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;

public:
  explicit TrackerNode(const rclcpp::NodeOptions & options);

  void armorsCallback(const autoaim_sys_interfaces::msg::Armors::ConstSharedPtr & armors);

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
    template <typename T>
    requires requires(T & t)
    { t.x; t.y; }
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
    template <typename T>
    requires requires(T & t)
    { t.x; t.y; t.z; }
    constexpr inline double
    dist3D(const T & t1, const T & t2) const
    {
      return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y) + square(t1.z - t2.z));
    }
};
}


#endif // TRACKER_PACKAGE__TRACKER_NODE_HPP_
