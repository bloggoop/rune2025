/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-10-05 20:49:48
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-10-05 20:58:24
 * @FilePath: /Sentry_AutoSystem/src/rm_serial_driver/include/rm_serial_driver/packet.hpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */
// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__PACKET_HPP_
#define RM_SERIAL_DRIVER__PACKET_HPP_
#define PLAN_SIZE 5
#include <algorithm>
#include <cstdint>
#include <vector>

namespace rm_serial_driver
{
struct SendPacket
{
  uint8_t CF_SOF;  // 0
  uint8_t TgtStatus;
  uint16_t PH1;
//  int16_t Yaw;
//  int16_t Pitch;
  float Yaw;
  float Pitch;
  uint32_t posPredictTrackingCount;
  uint16_t PH2;
  uint8_t PH3;
  uint8_t CF_EOF;  // 15
  uint16_t checksum = 0; 
}__attribute__((packed));

struct ReceivePacket
{
  uint8_t _SOF;
  float time_stamp;
  float w_q;  // 四元数
  float x_q;
  float y_q;
  float z_q;
//  float accel[3];
//  float gyro[3];
//  float cov_meas[9];
  uint8_t _EOF;
  uint16_t checksum = 0; 
} __attribute__((packed));  // 之后还会添加参数(暂时没把帧头帧尾删掉)

struct DemarcatePacket
{
  uint8_t _SOF;
  float time_stamp;
  float w_q;  // 四元数
  float x_q;
  float y_q;
  float z_q;
  float accel[3];
  float gyro[3];
  float cov_meas[9];
  uint8_t _EOF;
  uint16_t checksum = 0;
} __attribute__((packed));


inline ReceivePacket fromVector(const std::vector<uint8_t> & data)
{
  ReceivePacket packet;
  std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
  return packet;
}

template <typename T>
inline std::vector<uint8_t> toVector(const T & data)
{
  std::vector<uint8_t> packet(sizeof(T));
  std::copy(
    reinterpret_cast<const uint8_t *>(&data), reinterpret_cast<const uint8_t *>(&data) + sizeof(T),
    packet.begin());
  return packet;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__PACKET_HPP_
