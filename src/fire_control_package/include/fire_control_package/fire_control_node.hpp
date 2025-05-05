/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2024-00-19 22:36:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @FilePath: src/fire_control_package/include/fire_control_package/fire_control_node.hpp
 * @Description: Fire Control Node.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef FIRE_CONTROL_PACKAGE__FIRE_CONTROL_NODE_HPP_
#define FIRE_CONTROL_PACKAGE__FIRE_CONTROL_NODE_HPP_

// ROS2 .h

// clang-format off
// C++
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <unordered_map>
#include <algorithm>
#include <ranges>
#include <cmath>
#include <chrono>
// clang-format on

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

// ROS2
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>

#include "autoaim_sys_interfaces/msg/serial_data.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/invincible_state.hpp"
#include "autoaim_sys_interfaces/msg/tracked_rune.hpp"
#include "drivers_interfaces/msg/serial_data.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// Debug Message
#include "autoaim_sys_interfaces/msg/fire_control_debug.hpp"

// TF2
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "tf2_ros/transform_listener.h"

// Protocol
#include "fire_control_package/protocol.hpp"

// Bullet Solve
#include "fire_control_package/bullet_solve.hpp"

//trajectory
#include "fire_control_package/TrajectoryPlanning.hpp"

namespace rm
{
namespace rm_msg
{
using namespace autoaim_sys_interfaces::msg;
using namespace drivers_interfaces::msg;
};  // namespace rm_msg

class FireControlNode : public rclcpp::Node
{
  /*
    Sentry: 0
    Hero: 1
    Infantry: 2
  */
  static constexpr int ROBOT_TYPE = 2;
  struct GimbalInformation
  {
    rclcpp::Time yaw_stamp;
    double yaw_rate;
    double yaw;
    double yaw_accel;
    int next_armor_id;
    GimbalInformation(rclcpp::Time yaw_stamp, double yaw_rate, double yaw, double yaw_accel, int next_armor_id)
    : yaw_stamp(yaw_stamp), yaw_rate(yaw_rate), yaw(yaw), yaw_accel(yaw_accel), next_armor_id(next_armor_id) {}
  };
 
  struct EulerAngle
  {
    double roll;
    double pitch;
    double yaw;
  };
  enum class ArmorSize
  {
    SMALL,
    BIG
  };
  enum class AutoAimMode : uint8_t
  {
    NORMAL_MODE = 0x00,
    AUTO_AIM_MODE = 0x01
  };
  const std::unordered_map<std::string, int> label_2_index = {
    {"One",     0},
    {"Two",     1},
    {"Three",   2},
    {"Four",    3},
    {"Five",    4},
    {"Outpost", 5},
    {"Sentry",  6},
    {"Base",    7},
  };

  struct LinearResultUnit
  {
    bool is_ok = false;
    rclcpp::Time observe_stamp{};
    rclcpp::Time now_stamp{};
    rclcpp::Time hit_stamp{};
    autoaim_sys_interfaces::msg::TargetState observe_state{};
    autoaim_sys_interfaces::msg::TargetState now_state{};
    autoaim_sys_interfaces::msg::TargetState hit_state{};
    double aim_yaw{};
    double aim_pitch{};
    double bullet_flight_time{};
  };
  struct SpinResultUnit
  {
    bool is_ok = false;
    std::string unit_type;
    autoaim_sys_interfaces::msg::SpinningState observe_state{};
    autoaim_sys_interfaces::msg::SpinningState now_state{};
    autoaim_sys_interfaces::msg::SpinningState hit_state{};
    autoaim_sys_interfaces::msg::SpinningState aim_armor_now_state{}; // 瞄准的装甲板当前时刻的状态
    autoaim_sys_interfaces::msg::SpinningState aim_armor_hit_state{}; // 瞄准的装甲板击中时刻的状态
    autoaim_sys_interfaces::msg::SpinningState aim_hit_predict_state{};//对面车体通过yaw队列更新后的状态
    rclcpp::Time observe_stamp{};
    rclcpp::Time now_stamp{};
    rclcpp::Time hit_stamp{};
    double relativeAngle;
    double aim_yaw{};
    double aim_pitch{};
    double bullet_flight_time{};
  };

  struct RuneResultUnit
  {
    bool is_ok = false;
    std::string rune_type;
    [[maybe_unused]] autoaim_sys_interfaces::msg::TargetState observe_state{};
    [[maybe_unused]] autoaim_sys_interfaces::msg::TargetState now_state{};
    autoaim_sys_interfaces::msg::TargetState hit_state{};
    [[maybe_unused]] rclcpp::Time observe_stamp{};
    [[maybe_unused]] rclcpp::Time now_stamp{};
    rclcpp::Time hit_stamp{};

    double aim_yaw{};
    double aim_pitch{};
    double bullet_flight_time{};
  };
  struct ShootFrequency
  {
    uint8_t low  = 16;
    uint8_t mid  = 20;
    uint8_t max = 28;
  };
  

  struct ShootEvaluationParams
  {
    // 最大弹丸飞行时间, 超过此值则认为难以击中不进行射击
    double max_bullet_flight_time = 0.5;
    // 安全弹丸飞行时间, 低于此值则认为有极高命中率
    double safe_bullet_flight_time = 0.12;
    // 中远距离弹丸飞行时间
    double far_bullet_flight_time = 0.35;
    // 发弹延迟时间, 单位s
    double shoot_delay_time = 0.075;
    // 通讯延迟, 单位s
    double serial_delay_time = 0.001;
    // 云台跟随目标, 还是瞄中间, 只用于反陀螺
    bool gimbal_follow_target = true;
    // 击打中间和跟随的转速阈值
    double spinning_speed_threshold = 1.5*M_PI;
    // 当滤波器丢失锁定的目标后, 持续跟踪多久目标
    double keep_look_time = 0.5;
    // 火控, 可接受的yaw偏差百分比
    double yaw_allow_ratio = 1.2;
    // 火控, 可接受的pitch偏差百分比
    double pitch_allow_ratio = 3.0;
    double bullet_speed = 28.0;
    // 调整弹道
    double yaw_offset = -0.3;
    // 调整弹道
    double pitch_offset = -0.3;
    // 丢识别后允许一段时间内提供开火选择
    double target_valid_for_fire_time = 2;
    //开火准备时间
    double fire_time = 0.06;
    //关火准备时间
    double stop_fire_time = 0.06;
    double max_tracker_dist = 7.0;
    double hight_shoot_dist = 5.0;
    int change_threshold_up = 4;
    int change_threshold_down = 1;
    double speed_threshold_up = 2.094;
    double speed_threshold_down = 1.047;
  };

  enum class FireCommand
  {
    OPEN_FIRE, // 开火
    CEASE_FIRE, // 停火
    PRE_AIM, // 预瞄准
    WAIT_COMMAND // 等待指令
  };

  enum class TrackerModelType
  {
    CV_MODEL,
    SPINNING_MODEL
  };

public:
  explicit FireControlNode(const rclcpp::NodeOptions & options);

private:
  Eigen::Vector<double, 6> state{0,0,0,0,0,0};
  //云台yaw的数据
  std::vector<GimbalInformation> select_trajectory_armor{};
  //储存四块装甲板yaw的数据
  std::vector<std::vector<std::pair<double, double>>> armor_yaw_data{};
  //云台pitch数据
  std::vector<GimbalInformation> select_pitch{};
  //进行角度限制后的yaw轴角度
  std::vector<GimbalInformation> trajectory_armor{};   
  //用来轨迹规划拼接用的yaw
  std::vector<GimbalInformation> Storage_splicing_yaw {};
  //轨迹规划中用来拼接时间用
  std::vector<std::pair<rclcpp::Time, rclcpp::Time>> tr_time_que;
  //轨迹规划中拼接完成后的完整曲线
  std::vector<GimbalInformation> all_yaw{};
  //轨迹规划中用来储存上次yaw曲线用的曲线
  std::vector<GimbalInformation> ready_tr_yaw{};
  //获取角度开始时间             
  rclcpp::Time getyawstart_time; 
  //下一块装甲板id
  int next_armor_id = 0;
  //用来对比的id
  int compare_id = 0;
  //轨迹规划用来进行开火判断
  int select_id = -1;
  //存储轨迹规划结束的时间
  rclcpp::Time compare__trtime;
  // ID Lock
  int id_lock_ = -1;
  rclcpp::Time id_lock_stamp_ = this->now();
  // lock mode
  int lock_mode_ = 0;
  // now aim mode
  std::string autoaim_mode_ = "normal";
  // Enemy Sentry Invincible
  bool enemy_sentry_invincible_ = true;
  // Allow to Attack Outpost
  bool allow_attack_outpost_ = false;
  // Allow to Attack Engineer
  bool allow_attack_engineer_ = false;
  // invincible state
  std::array<bool, 6> is_invincible;

  TrackerModelType model_type = TrackerModelType::CV_MODEL;

  ShootEvaluationParams shoot_params_;
  ShootFrequency shoot_freq_;

  rclcpp::CallbackGroup::SharedPtr send_serial_group_ =
    create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  rclcpp::Subscription<rm_msg::TrackedUnits>::SharedPtr sub_tracker_units_;
  rclcpp::Subscription<rm_msg::TrackedSpinningUnits>::SharedPtr sub_tracker_spinning_units_;
  rclcpp::Subscription<rm_msg::TrackedSpinningUnits>::SharedPtr sub_tracker_balance_spinning_units_;
  rclcpp::Subscription<rm_msg::TrackedSpinningUnits>::SharedPtr sub_tracker_outpost_spinning_units_;
  rclcpp::Subscription<rm_msg::TrackedRune>::SharedPtr          sub_tracker_rune_units_;
  rclcpp::Publisher<drivers_interfaces::msg::SerialData>::SharedPtr send_serial_data_;
  rclcpp::Subscription<rm_msg::InvincibleState>::SharedPtr sub_invincible_state_;
  rclcpp::TimerBase::SharedPtr control_gimbal_timer_;
  rclcpp::TimerBase::SharedPtr update_param_timer_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_{nullptr};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf2_static_broadcaster_;

  rm_msg::TrackedUnits                    linear_target_status_;
  std::array<std::deque<rclcpp::Time>, 8> linear_chi_change_time_;
  rm_msg::TrackedSpinningUnits            spinning_target_status_;
  rm_msg::TrackedRune                     rune_target_status_;
  std::shared_ptr<BulletSolve>            bullet_solve_;

  void tracked_linear_unitsCallback(const rm_msg::TrackedUnits::ConstSharedPtr& units);
  void get_yaw_queue(int unit_id);
  void tracked_spinning_unitsCallback(const rm_msg::TrackedSpinningUnits::ConstSharedPtr& spinning_units);
  void tracked_balance_spinning_unitsCallback(const rm_msg::TrackedSpinningUnits::ConstSharedPtr& balance_spinning_units);
  void tracked_outpost_spinning_unitsCallback(const rm_msg::TrackedSpinningUnits::ConstSharedPtr& outpost_spinning_units);
  void tracked_rune_unitsCallback(const rm_msg::TrackedRune::ConstSharedPtr& rune_units);
  void invincible_stateCallback(const rm_msg::InvincibleState::ConstSharedPtr& invincible_states);
  void updateLockId();
  double get_yaw(rclcpp::Time time);
  double get_pitch(rclcpp::Time time);
  int getLockIdForSentry
  (int last_lock_id,
   const rclcpp::Time& now_stamp,
   const rm_msg::TrackedUnits& ls,
   const rm_msg::TrackedSpinningUnits& ss);
  int getLockIdForHero
  (int last_lock_id,
   const rclcpp::Time& now_stamp,
   const rm_msg::TrackedUnits& ls,
   const rm_msg::TrackedSpinningUnits& ss);
  int getLockIdForInfantry
  (int last_lock_id,
   const rclcpp::Time& now_stamp,
   const rm_msg::TrackedUnits& ls,
   const rm_msg::TrackedSpinningUnits& ss);

  std::pair<double, double> getBigBulletOffset(double dtheta, double distance);
  LinearResultUnit computeLinearAim();
  SpinResultUnit computeSpinningAim();
  RuneResultUnit computeRuneAim();
  void controlGimbalCallback();
  void sendHealthCheck();
  /**
   * @brief 从ROS2参数服务器定义参数
   */
  void declareParams();
  /**
   * @brief 从ROS2参数服务器更新参数
   */
  void updateParams();
  /**
   * @brief 从ROS2参数服务器检查参数
   */
  void checkParams();


  // 根据云台角度, 计算和目标的偏差, 得出是否可以开火
  bool isGimbalOrientationInAllowableRange(
    double aim_target_distance,
    EulerAngle expect_orientation,
    EulerAngle gimbal_orientation,
    ArmorSize armor_size);
  bool isGimbalOrientationInAllowableRange(
    EulerAngle expect_orientation,
    EulerAngle gimbal_orientation,
    double yaw_range,
    double pitch_range);

  EulerAngle getGimbalEulerAngle();
  EulerAngle Quaterniond2EulerAngle(const Eigen::Quaterniond & q);

  // unused
  [[maybe_unused]]double getGimbalDist(const rm_msg::TrackedUnit & tracked_unit);
  // unused
  [[maybe_unused]]double getGimbalForwardDist(const rm_msg::TrackedUnit & tracked_unit);

  // debug
  rclcpp::Publisher<autoaim_sys_interfaces::msg::FireControlDebug>::SharedPtr pub_debug_msg_;
  autoaim_sys_interfaces::msg::FireControlDebug debug_msg_;
  
  constexpr inline double rad2deg(double rad) { return rad / M_PI * 180.0; }
  constexpr inline double deg2rad(double deg) { return deg / 180.0 * M_PI; }
  static inline double std_rad(double angle)
  {
    const double result = std::fmod(angle + M_PI, 2.0 * M_PI);
    if (result <= 0.0) return result + M_PI;
    return result - M_PI;
  }
  // constexpr inline double c(const double a, const double b) { return std::sqrt(a * a + b * b); }
  // constexpr inline double csq(const double a, const double b) { return a * a + b * b; }
  static inline rm_msg::TargetState updateLinearStatus(
    const rm_msg::TargetState & status, const double dt)
  {
    auto s = status;
    s.x += s.dx * dt;
    s.y += s.dy * dt;
    s.z += s.dz * dt;
    return s;
  }
  static inline rm_msg::SpinningState updateSpinStatus(
    const rm_msg::SpinningState & status, const double dt)
  {
    auto s = status;
    s.center_x += s.center_dx * dt;
    s.center_y += s.center_dy * dt;
    s.center_z += s.center_dz * dt;
    s.theta += s.dtheta * dt;
    s.theta = std_rad(s.theta);
    return s;
  }
};
}  // namespace rm

#endif  //FIRE_CONTROL_PACKAGE__FIRE_CONTROL_NODE_HPP_