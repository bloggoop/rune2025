/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2024-00-19 22:36:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @FilePath: src/fire_control_package/include/fire_control_package/protocol.hpp
 * @Description: Serial Protocol.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef PROTOCOL_HPP
#define PROTOCOL_HPP

namespace rm
{
  struct UploadCMD_1
  {
    float INSTimeCost{};
    float q_w{};
    float q_x{};
    float q_y{};
    float q_z{};
    uint8_t autoaim_status{};
    uint8_t my_team{};
    uint8_t AllowToAttackOutpost{};
    uint8_t IsEnemySentryInvincible{};
  } __attribute__((__packed__));

  struct UploadCMD_2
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

  struct DownloadCMD_1
  {
    uint8_t target_status = 0;
    uint8_t allow_shoot = 0;  // 0: not allowed, 1: allowed
    uint8_t shoot_frequency{}; // p.s. 限幅使用
    float   yaw{};
    float   pitch{};
    uint8_t health_check{};
  } __attribute__((__packed__));

  struct DownloadCMD_2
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


#endif //PROTOCOL_HPP
