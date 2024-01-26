/*
 * @Author: Zheng Junzhe zjz0@outlook.com
 * @Date: 2024-01-25 00:00:00
 * @FilePath: /Sentry_AutoSystem/src/drivers/include/drivers/serial_bridge.hpp
 * @Description: Packet Define.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef DRIVER_INCLUDE_DRIVER_PACKET_HPP_
#define DRIVER_INCLUDE_DRIVER_PACKET_HPP_

#include "serial/v8stdint.h"

namespace rm
{
struct SendPacket
{
//  uint8_t CF_SOF{};  // 0
  uint8_t TgtStatus{};
  uint16_t PH1{};
  float Yaw{};
  float Pitch{};
  uint32_t posPredictTrackingCount{};
  uint16_t PH2{};
  uint8_t PH3{};
//  uint8_t CF_EOF{};  // 15
  uint16_t checksum = 0;
} __attribute__((packed));
}


#endif //DRIVER_INCLUDE_DRIVER_PACKET_HPP_
