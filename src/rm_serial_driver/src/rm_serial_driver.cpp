// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#include "rm_serial_driver/rm_serial_driver.hpp"
// ROS2 .h
#include <tf2/LinearMath/Quaternion.h>
// C++ system
#include <cstdint>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>
// ROS2
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/packet.hpp"

#define PI 3.1415926

namespace rm_serial_driver
{
RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options),
  owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_WARN(get_logger(), "Start RMSerialDriver!");

  getParams();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  try {
    serial_driver_->init_port(device_name_, *device_config_);
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      receive_thread_ = std::thread(&RMSerialDriver::receiveData, this);
//      receive_thread_ = std::thread(&RMSerialDriver::receiveDemarcateData, this);
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      get_logger(), "Error creating serial port: %s - %s", device_name_.c_str(), ex.what());
    throw ex;
  }

  // Create Subscription
  //----------------------
  debug_dt_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/serial_dt", rclcpp::SensorDataQoS());

  this->declare_parameter("timestamp_offset", 0.0);
  tf2_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = rclcpp::Time(0);
  t.header.frame_id = "camera_frame";
  t.child_frame_id = "gimbal_frame";
  t.transform.translation.x = 15.45;
  t.transform.translation.y = 0;
  t.transform.translation.z = 30;
  t.transform.rotation.x = 0;
  t.transform.rotation.y = 0;
  t.transform.rotation.z = 0;
  t.transform.rotation.w = 1;
  tf2_static_broadcaster_->sendTransform(t);

  using std::chrono::operator""ms;
//  timer_ = this->create_wall_timer(
//    1ms, std::bind(&RMSerialDriver::testSendData, this));

  pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>(
    "/imu_stm32",
    rclcpp::SensorDataQoS());

}

void RMSerialDriver::testSendData()
{
  try {
    SendPacket packet;
    packet.CF_SOF = SENT_SOF;
    packet.PH1 = 0;  // 暂时都设为0
    packet.PH2 = 0;
    packet.PH3 = 0;
    packet.TgtStatus = tmp++ % 4;
    packet.posPredictTrackingCount = 40;  // 发一些数

    if (yaw_ > 10) k = -1.0;
    if (yaw_ < -10) k = 1.0;
    yaw_ += k * 0.1;
    pitch_ = 10.0;
    packet.Pitch = (int16_t)(pitch_ * 100);
    packet.Yaw = (int16_t)(yaw_ * 100);
//    RCLCPP_INFO(this->get_logger(), "Yaw: %d, Pitch: %d", packet.Yaw, packet.Pitch);
    packet.CF_EOF = SENT_EOF;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));

    std::vector<uint8_t> data = toVector(packet);
    serial_driver_->port()->send(data);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

RMSerialDriver::~RMSerialDriver()
{
  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (serial_driver_->port()->is_open()) {
    serial_driver_->port()->close();
  }

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}
void RMSerialDriver::receiveData()
{
  target_pub_ = this->create_publisher<autoaim_sys_interfaces::msg::SerialData>(
    "/serial/PT_pose", rclcpp::SensorDataQoS());
  std::vector<uint8_t> data(sizeof(ReceivePacket));
  data.resize(sizeof(ReceivePacket));
  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(data);
      ReceivePacket packet = fromVector(data);
      auto start = this->now();
      //if (packet._SOF == RECV_SOF && packet._EOF == RECV_EOF) 
      if(
        crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet)))
      {
//        autoaim_sys_interfaces::msg::SerialData target;
//        // set publish msg
//        tf2::Quaternion q_(packet.x_q, packet.y_q, packet.z_q, -packet.w_q);
//        q_.normalize();
//
//        target.pose.orientation = tf2::toMsg(q_);
//        target.cost = packet.time_stamp;
//        target.header.stamp = this->now();
//        target.header.frame_id = frame_name_;
        // const rclcpp::Time now_stamp = this->now();
        // const double dt = (now_stamp - last_rec_stamp).seconds();
        // last_rec_stamp = now_stamp;
        // RCLCPP_INFO(this->get_logger(), "The dt is %lf", dt);
         std_msgs::msg::Float64 _dt;
         _dt.data = packet.time_stamp;
         debug_dt_->publish(_dt);
//        target_pub_->publish(target);
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = start - rclcpp::Duration::from_nanoseconds(packet.time_stamp * 1000000);
        t.child_frame_id = "odom_frame";
        t.header.frame_id = "gimbal_frame";
        // RCLCPP_INFO(this->get_logger(), "Quaternion: %lf, %lf, %lf, %lf", packet.x_q,
        // packet.y_q , packet.z_q, packet.w_q);
        tf2::Quaternion q(packet.x_q, packet.y_q, packet.z_q, -packet.w_q);
        // tf2::Quaternion q(0, 0, 0, 1);
        q.normalize();
        t.transform.rotation = tf2::toMsg(q);

        tf_broadcaster_->sendTransform(t);
      } 
      else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "check error %X %X %X",packet.checksum,packet._EOF,packet._SOF);
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
      reopenPort();
    }
  }
}

void RMSerialDriver::sendData(const autoaim_sys_interfaces::msg::SerialData::SharedPtr msg)
{
  tf2::Quaternion q(
    msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z,
    msg->pose.orientation.w);
  double roll = 0, yaw = 0, pitch = 0;
  tf2::Matrix3x3 m(q);
  m.getRPY(roll, pitch, yaw);
  try {
    SendPacket packet;
    packet.CF_SOF = SENT_SOF;
    packet.PH1 = 0;  // 暂时都设为0
    packet.PH2 = 0;
    packet.PH3 = 0;
    packet.TgtStatus = tmp++ % 4;
    packet.posPredictTrackingCount = 40;  // 发一些数
//    pitch = -10.0;
//    yaw = 40.0;
    packet.Pitch = (int16_t)(pitch * 100);
    packet.Yaw = (int16_t)(yaw * 100);
//    RCLCPP_INFO(this->get_logger(), "Yaw: %d, Pitch: %d", packet.Yaw, packet.Pitch);
    packet.CF_EOF = SENT_EOF;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));
    
    std::vector<uint8_t> data = toVector(packet);
    serial_driver_->port()->send(data);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::receiveDemarcateData()
{
  std::vector<uint8_t> data(sizeof(DemarcatePacket));
  data.reserve(sizeof(DemarcatePacket));
  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(data);
      DemarcatePacket packet;
      std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
      auto start = this->now();
      if(
        crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet)))
      {
        sensor_msgs::msg::Imu imu_msg;

        std_msgs::msg::Float64 _dt;
        _dt.data = packet.time_stamp;
        debug_dt_->publish(_dt);

        tf2::Quaternion q(packet.x_q, packet.y_q, packet.z_q, -packet.w_q);
        q.normalize();

        imu_msg.header.stamp = start - rclcpp::Duration::from_nanoseconds(packet.time_stamp * 1000000);;
        imu_msg.orientation = tf2::toMsg(q);
        imu_msg.header.frame_id = "IMU";
        imu_msg.linear_acceleration.x = packet.accel[0];
        imu_msg.linear_acceleration.y = packet.accel[1];
        imu_msg.linear_acceleration.z = packet.accel[2];
        imu_msg.angular_velocity.x = packet.gyro[0];
        imu_msg.angular_velocity.y = packet.gyro[1];
        imu_msg.angular_velocity.z = packet.gyro[2];

        pub_imu_->publish(imu_msg);
      }
      else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "check error %X %X %X",packet.checksum,packet._EOF,packet._SOF);
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
      reopenPort();
    }
  }
}

void RMSerialDriver::getParams()
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "");
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 0);
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "");

    if (fc_string == "none") {
      fc = FlowControl::NONE;
    } else if (fc_string == "hardware") {
      fc = FlowControl::HARDWARE;
    } else if (fc_string == "software") {
      fc = FlowControl::SOFTWARE;
    } else {
      throw std::invalid_argument{
        "The flow_control parameter must be one of: none, software, or hardware."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "");

    if (pt_string == "none") {
      pt = Parity::NONE;
    } else if (pt_string == "odd") {
      pt = Parity::ODD;
    } else if (pt_string == "even") {
      pt = Parity::EVEN;
    } else {
      throw std::invalid_argument{"The parity parameter must be one of: none, odd, or even."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "");

    if (sb_string == "1" || sb_string == "1.0") {
      sb = StopBits::ONE;
    } else if (sb_string == "1.5") {
      sb = StopBits::ONE_POINT_FIVE;
    } else if (sb_string == "2" || sb_string == "2.0") {
      sb = StopBits::TWO;
    } else {
      throw std::invalid_argument{"The stop_bits parameter must be one of: 1, 1.5, or 2."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ =
    std::make_unique<drivers::serial_driver::SerialPortConfig>(baud_rate, fc, pt, sb);
}

void RMSerialDriver::reopenPort()
{
  RCLCPP_WARN(get_logger(), "Attempting to reopen port");
  try {
    if (serial_driver_->port()->is_open()) {
      serial_driver_->port()->close();
    }
    serial_driver_->port()->open();
    RCLCPP_INFO(get_logger(), "Successfully reopened port");
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while reopening port: %s", ex.what());
    if (rclcpp::ok()) {
      rclcpp::sleep_for(std::chrono::seconds(1));
      reopenPort();
    }
  }
}

}  // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
