/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-10-05 19:13:39
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-10-05 20:57:44
 * @FilePath: /Sentry_AutoSystem/src/rm_serial_driver/include/rm_serial_driver/rm_serial_driver.hpp
 * @Description: 串口节点
 * 
 * Copyright (c) 2023 by ChenJun, All Rights Reserved. 
 * Licensed under the Apache-2.0 License.
 */

#ifndef RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
#define RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_

#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>

// C++
#if __cplusplus >= 201103L
#include <future>
#include <thread>
#endif
#include <memory>
#include <string>
#include <vector>

// ROS2
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/sensor_msgs/msg/imu.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <serial_driver/serial_driver.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "autoaim_sys_interfaces/msg/serial_data.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
namespace rm_serial_driver
{
class RMSerialDriver : public rclcpp::Node
{
public:
  explicit RMSerialDriver(const rclcpp::NodeOptions & options);

  ~RMSerialDriver() override;

private:
  void getParams();

  void receiveData();
  void receiveDemarcateData();

  void sendData(const autoaim_sys_interfaces::msg::SerialData::SharedPtr msg);

  rclcpp::TimerBase::SharedPtr timer_;
  void testSendData(void);
  double pitch_ = 0;
  double yaw_ = 0;
  double k = 1.0;

  void reopenPort();
  // Serial port
  std::unique_ptr<IoContext> owned_ctx_;
  std::string device_name_;
  std::string frame_name_ = "target";
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf2_static_broadcaster_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::SerialData>::SharedPtr target_sub_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::SerialData>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_dt_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  int tmp = 1;
  std::thread receive_thread_;
  const uint8_t SENT_SOF = 0x66;

  const uint8_t SENT_EOF = 0x88;
  const uint8_t RECV_SOF = 0x66;
  const uint8_t RECV_EOF = 0x88;

  // rclcpp::Time last_rec_stamp = this->now();
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
