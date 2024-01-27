/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2024-00-19 22:36:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @FilePath: src/fire_control_package/include/fire_control_package/protocol.hpp
 * @Description: Serial Protocol.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef BUILD_PROTOCOL_HPP
#define BUILD_PROTOCOL_HPP

namespace rm
{
  struct RECEIVE_CMD_1
  {
    float INSTimeCost{};
    float q_w{};
    float q_x{};
    float q_y{};
    float q_z{};
  } __attribute__((__packed__));

  struct RECEIVE_CMD_2
  {
    float INSTimeCost{};
    float q_w{};
    float q_x{};
    float q_y{};
    float q_z{};
    float accel[3]{};
    float gyro[3]{};
    float cov_meas[9]{};
  } __attribute__((__packed__));

  struct SEND_CMD_1
  {
    uint8_t TgtStatus{};
    uint16_t PH1{};
    float Yaw{};
    float Pitch{};
    uint32_t posPredictTrackingCount{};
    uint16_t PH2{};
    uint8_t PH3{};
  } __attribute__((__packed__));
}


#endif //BUILD_PROTOCOL_HPP
