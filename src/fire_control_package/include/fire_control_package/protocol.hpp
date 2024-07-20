/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2024-07-01 22:36:05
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
// Serial Communication Protocol
/**
 * @author Zheng Junzhe
 * @version 1.1.0
 * @brief 基础下传协议，仅包含需要高FPS发送的信息
 * @warning 禁止更改
 *
 * @param INSTimeCost from BMI088_Read to CDC_Send2miniPC_Data Time cost, in milliseconds
 * @param q_w Quaternion w
 * @param q_x Quaternion x
 * @param q_y Quaternion y
 * @param q_z Quaternion z
 * @param autoaim_mode 自瞄模式 (normal: 0x00, autoaim: 0x01, small_rune: 0x02, big_rune: 0x03)
 */
struct UploadCMD_1
{
  float   INSTimeCost;  // from BMI088_Read to CDC_Send2miniPC_Data Time cost, in milliseconds
  float   q_w;          // Quaternion w
  float   q_x;          // Quaternion x
  float   q_y;          // Quaternion y
  float   q_z;          // Quaternion z
  uint8_t autoaim_mode; // 自瞄模式
} __attribute__((__packed__));

/**
 * @author Zheng Junzhe
 * @version 1.1.0
 * @brief 标定下传协议，仅在标定时使用，不应上场
 * @warning 禁止更改
 *
 * @param INSTimeCost from BMI088_Read to CDC_Send2miniPC_Data Time cost, in milliseconds
 * @param q_w Quaternion w
 * @param q_x Quaternion x
 * @param q_y Quaternion y
 * @param q_z Quaternion z
 * @param accel INS accel
 * @param gyro INS gyro
 * @param autoaim_mode 自瞄模式 (normal: 0x00, autoaim: 0x01, small_rune: 0x02, big_rune: 0x03)
 */
struct UploadCMD_2
{
  float   INSTimeCost;  // from BMI088_Read to CDC_Send2miniPC_CI_Cali_Data Time cost, in milliseconds
  float   q_w;          // Quaternion w
  float   q_x;          // Quaternion x
  float   q_y;          // Quaternion y
  float   q_z;          // Quaternion z
  float   accel[3];     // INS accel
  float   gyro[3];      // INS gyro
  uint8_t autoaim_mode; // 自瞄模式
} __attribute__((__packed__));

/**
 * @author Zheng Junzhe
 * @version 1.1.0
 * @brief 裁判系统信息下传协议
 *
 * @param my_team 我方队伍颜色 (Red: 0x1F, Blue: 0xF1)
 */
struct UploadCMD_3
{
  uint8_t my_team; // 我方队伍颜色
} __attribute__((__packed__));

/**
 * @author Chen Guo
 * @version 1.1.0
 * @brief 哨兵裁判系统信息下传协议
 * 
 * @param autoaim_mode 自瞄模式
 * @param my_team 我方队伍颜色
 * @param InvincibleTarget 无敌目标,第0位为裁判系统读取检测，1~5位对应对方前5号车，6位为哨兵
 * @param AllowToAttackOutpost 允许攻击前哨站
 * @param AllowToAttackEngineer 允许攻击工程
*/
struct UploadCMD_4
{
  uint8_t autoaim_mode; // 自瞄模式
  uint8_t my_team;      // 我方队伍颜色
  uint8_t InvincibleTarget;
  uint8_t AllowToAttackOutpost;
  uint8_t AllowToAttackEngineer;
} __attribute__((__packed__)); 

/**
 * @author Zheng Junzhe
 * @version 1.1.0
 * @brief 自瞄信息下载协议
 *
 * @param target_state 0: 没有捕获目标, 1: 捕获目标
 * @param target_label 锁定的目标
 * @param allow_shoot 0: 停火, 1: 开火
 * @param shoot_frequency 射击频率(不一定是真的)
 * @param yaw 单位: rad
 * @param pitch 单位: rad
 * @param autoaim_debug_show 自瞄调试信息
 * @param health_check 健康检测
 */
struct DownloadCMD_1
{
  uint8_t target_state;        // 0: 没有捕获目标， 1: 捕获目标
  uint8_t target_label;        // 锁定的目标
  uint8_t allow_shoot;         // 0: 停火， 1: 开火
  uint8_t shoot_frequency;     // 射击频率(不一定是真的)
  float yaw;                   // rad
  float pitch;                 // rad
  uint16_t autoaim_debug_show; // 自瞄调试信息
  uint8_t health_check;        // 健康检测
} __attribute__((__packed__));
}

#endif // PROTOCOL_HPP
