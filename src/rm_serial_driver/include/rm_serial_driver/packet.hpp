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
    uint8_t _SOF;         // Start of frame
    //uint8_t flg;         // Flag
    int16_t x;           // x
    uint16_t y;          // y
    int16_t z;           // z
    int16_t rx;          // vector x
    int16_t ry;          // vector y
    int16_t rz;          // vector z
    double time_stamp; // time_stamp
    //uint8_t type;        // Target type
    uint8_t _EOF;         // End of frame
} __attribute__((packed));


struct ReceivePacket
{
  uint8_t _SOF;             // Start of frame
  int16_t x;           // x
  uint16_t y;          // y
  int16_t z;           // z
  double x_q;          //四元数
  double y_q;
  double z_q;
  double w_q;
  double time_stamp;
  uint8_t _EOF;             // End of frame
} __attribute__((packed));//之后还会添加参数

inline ReceivePacket fromVector(const std::vector<uint8_t> & data)
{
  ReceivePacket packet;
  std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
  return packet;
}

inline std::vector<uint8_t> toVector(const SendPacket & data)
{
  std::vector<uint8_t> packet(sizeof(SendPacket));
  std::copy(
    reinterpret_cast<const uint8_t *>(&data),
    reinterpret_cast<const uint8_t *>(&data) + sizeof(SendPacket), packet.begin());
  return packet;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__PACKET_HPP_
