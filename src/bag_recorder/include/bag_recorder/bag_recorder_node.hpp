/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 21:08:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2024-07-08 12:12:00
 * @FilePath: src/bag_recorder/include/bag_recorder/bag_recorder_node.hpp
 * @Description: Rosbag Recorder Node.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */
#ifndef BAG_RECORDER__BAG_RECORDER_NODE_HPP_
#define BAG_RECORDER__BAG_RECORDER_NODE_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"

#include "std_msgs/msg/float32.hpp"
#include "rcl_interfaces/msg/log.hpp"
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_rune.hpp"
#include "rune_sys_interfaces/msg/fanblade.hpp"
#include "rune_sys_interfaces/msg/target.hpp"

#include <filesystem>

#include <sys/statfs.h>

namespace rm
{
template <class MessageT>
concept HeaderMessageT = requires(MessageT &t)
{ t.header; };
template <class MessageT>
concept NoHeaderMessageT = !HeaderMessageT<MessageT>;

class BagRecorder : public rclcpp::Node
{
public:
  explicit BagRecorder(const rclcpp::NodeOptions & options);
  
private:
  static constexpr double MINIMUM_STORAGE_SPACE = 40.0; // GB
  const std::string rosbag_save_source_path_ = "rosbag/";
  std::string rosbag_save_path_{};
  std::unique_ptr<rosbag2_cpp::Writer> rosbag_writer_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;

  inline void refreshRosbagWriter()
  {
    rosbag_writer_.reset(new rosbag2_cpp::Writer);
    if (!isStorageEnough())
    {
      RCLCPP_WARN(this->get_logger(), "Storage space below %lf GB", MINIMUM_STORAGE_SPACE);
      return;
    }
    try
    {
      rosbag_writer_->open(rosbag_save_path_ + getNowDateStr());
    }
    catch(const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "rosbag open fail: %s, reset", e.what());
      rosbag_writer_.reset();
    }
  }

  inline std::string getNowDateStr()
  {
    const auto now = this->now();
    const auto nanoseconds = std::chrono::nanoseconds(now.nanoseconds());
    const auto time_point = std::chrono::time_point<std::chrono::system_clock>(nanoseconds);
    const std::time_t now_time_t = std::chrono::system_clock::to_time_t(time_point);
    const std::tm now_tm = *std::localtime(&now_time_t);
    std::ostringstream oss;
    oss << std::put_time(&now_tm, "%Y-%m-%d_%H-%M-%S");

    return oss.str();
  }

  bool isStorageEnough()
  {
    struct statfs diskInfo;
    statfs(rosbag_save_source_path_.c_str(), &diskInfo);
    const unsigned long long block_size = diskInfo.f_bsize;
    const unsigned long long available_space = diskInfo.f_bavail * block_size;
    const double available_space_GB = available_space >> 30;
    return available_space_GB > MINIMUM_STORAGE_SPACE;
  }

  template<typename... Args>
  void addSubscription(std::vector<rclcpp::SubscriptionBase::SharedPtr>& subscriptions, Args&&... args)
  { (subscriptions.emplace_back(std::forward<Args>(args)), ...); }

  template<HeaderMessageT MessageT>
  rclcpp::Subscription<MessageT>::SharedPtr create_sub(const std::string& topic_name, const rclcpp::QoS &qos)
  {
    auto callback =
    [this, topic_name](const MessageT::ConstSharedPtr& msg) -> void
    {
      if (UNLIKELY(!rosbag_writer_)) return;
      try
      {
        rosbag_writer_->write(*msg, topic_name, msg->header.stamp);
      }
      catch(const std::exception& e)
      {
        RCLCPP_ERROR(this->get_logger(), "Fail to write rosbag: %s, refresh", e.what());
        refreshRosbagWriter();
      }
    };
    return this->create_subscription<MessageT>(topic_name, qos, callback);
  }

  template<NoHeaderMessageT MessageT>
  rclcpp::Subscription<MessageT>::SharedPtr create_sub(const std::string& topic_name, const rclcpp::QoS &qos)
  {
    auto callback =
    [this, topic_name](const MessageT::ConstSharedPtr& msg) -> void
    {
      if (UNLIKELY(!rosbag_writer_)) return;
      try
      {
        rosbag_writer_->write(*msg, topic_name, this->now());
      }
      catch(const std::exception& e)
      {
        RCLCPP_ERROR(this->get_logger(), "Fail to write rosbag: %s, refresh", e.what());
        refreshRosbagWriter();
      }
    };
    return this->create_subscription<MessageT>(topic_name, qos, callback);
  }
};
}





#endif // BAG_RECORDER__BAG_RECORDER_NODE_HPP_