// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
#define RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_

#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <serial_driver/serial_driver.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
// C++ system
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "autoaim_sys_interfaces/msg/serial_data.hpp"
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

  void sendData(const autoaim_sys_interfaces::msg::SerialData::SharedPtr msg);

  void reopenPort();
  // Serial port
  std::unique_ptr<IoContext> owned_ctx_;
  std::string device_name_;
  std::string frame_name_ = "target";
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::SerialData>> filter;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::SerialData>::SharedPtr target_sub_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::SerialData>::SharedPtr target_pub_;
  int tmp = 1;
  std::thread receive_thread_;
  const uint8_t SENT_SOF = 0x66;
  const uint8_t SENT_EOF = 0x88;
  const uint8_t RECV_SOF = 0x66;
  const uint8_t RECV_EOF = 0x88;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
