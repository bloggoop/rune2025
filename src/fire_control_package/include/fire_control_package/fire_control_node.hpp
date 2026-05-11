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
#include "autoaim_sys_interfaces/msg/units.hpp"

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

// Trajectory
#include "tinympc/tiny_api.hpp"

namespace rm
{
namespace rm_msg
{
using namespace autoaim_sys_interfaces::msg;
using namespace drivers_interfaces::msg;
};  // namespace rm_msg

class FireControlNode : public rclcpp::Node
{
  enum class RobotType
  {
    UnKnown = -1,
    Sentry = 0,
    Hero = 1,
    Infantry = 2,
    AirRobot = 3
  };
  static constexpr RobotType ROBOT_TYPE = RobotType::Infantry;
  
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

  struct GimbalTrajPoint
  {
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    double yaw;
    double origin_yaw;
    double pitch;
    double origin_pitch;
    double yaw_dot;
    double yaw_ddot;
    double pitch_dot;
    double pitch_ddot;
    int open_fire;
  };

  class Planner
  {
  public:
    Planner(const double max_ddot, const double dt, const int horizon, const double max_iter = 10)
    : max_ddot_(max_ddot), dt_(dt), horizon_(horizon), max_iter_(max_iter)
    {
      Eigen::MatrixXd A{{1, dt_}, {0, 1}};
      Eigen::MatrixXd B{{0}, {dt_}};
      Eigen::VectorXd f{{0, 0}};
      Eigen::Matrix<double, 2, 1> Q{9e6, 0};
      Eigen::Matrix<double, 1, 1> R{1};
      tiny_setup(&solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, horizon_, 0);

      Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, horizon_, -1e17);
      Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, horizon_, 1e17);
      Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, horizon_ - 1, -max_ddot_);
      Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, horizon_ - 1, max_ddot_);
      tiny_set_bound_constraints(solver_, x_min, x_max, u_min, u_max);
      solver_->settings->max_iter = max_iter_;
    }
    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;
    ~Planner()
    {
      if (nullptr == solver_) return;
      delete solver_->solution;
      delete solver_->cache;
      delete solver_->settings;
      delete solver_->work;
      delete solver_;
    }

    Eigen::Matrix<double, 3, Eigen::Dynamic> plan(const Eigen::Matrix<double, 2, 1> & x0, const Eigen::Matrix<double, 2, Eigen::Dynamic> & x_ref)
    {
      tiny_set_x0(solver_, x0);
      solver_->work->Xref = x_ref;
      tiny_solve(solver_);

      Eigen::Matrix<double, 3, Eigen::Dynamic> results = Eigen::Matrix<double, 3, Eigen::Dynamic>::Zero(3, horizon_ - 1);

      for (int i = 0; i < horizon_ - 1; ++i) {
        results(0, i) = solver_->solution->x(0, i);
        results(1, i) = solver_->solution->x(1, i);
        results(2, i) = solver_->solution->u(0, i);
      }

      return results;
    }

    Eigen::Matrix<double, 3, Eigen::Dynamic> plan(const Eigen::Matrix<double, 2, Eigen::Dynamic> & x_ref)
    {
      const Eigen::Matrix<double, 2, 1> x0 = x_ref.col(0);
      return plan(x0, x_ref);
    }
    
  private:
    const double max_ddot_;
    const double dt_;
    const int horizon_;
    const double max_iter_;
    TinySolver *solver_{nullptr};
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
    rclcpp::Time observe_stamp;
    rclcpp::Time now_stamp;
    rclcpp::Time hit_stamp;
    autoaim_sys_interfaces::msg::TargetState observe_state;
    autoaim_sys_interfaces::msg::TargetState now_state;
    autoaim_sys_interfaces::msg::TargetState hit_state;
    double aim_yaw;
    double aim_pitch;
    double speed;
    double bullet_flight_time;
  };
  struct SpinResultUnit
  {
    bool is_ok = false;
    std::string unit_type;

    autoaim_sys_interfaces::msg::SpinningState observe_state;
    autoaim_sys_interfaces::msg::SpinningState now_state;
    autoaim_sys_interfaces::msg::SpinningState hit_state;
    autoaim_sys_interfaces::msg::SpinningState aim_armor_now_state;   // 瞄准的装甲板当前时刻的状态
    autoaim_sys_interfaces::msg::SpinningState aim_armor_hit_state;   // 瞄准的装甲板击中时刻的状态
    autoaim_sys_interfaces::msg::SpinningState aim_hit_predict_state; //对面车体通过yaw队列更新后的状态
    rclcpp::Time observe_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time now_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time hit_stamp{0, 0, RCL_ROS_TIME};
    
    double relativeAngle;
    double aim_yaw;
    double aim_yaw_dot;
    double aim_yaw_ddot;
    double aim_yaw_motor_current;
    double aim_pitch;
    double aim_pitch_dot;
    double aim_pitch_ddot;
    double aim_pitch_motor_current;
    bool open_fire_in_plan;
    double bullet_flight_time;
  };

  struct RuneResultUnit
  {
    bool is_ok = false;
    std::string rune_type;
    autoaim_sys_interfaces::msg::TargetState observe_state;
    autoaim_sys_interfaces::msg::TargetState now_state;
    autoaim_sys_interfaces::msg::TargetState hit_state;
    rclcpp::Time observe_stamp;
    rclcpp::Time now_stamp;
    rclcpp::Time hit_stamp;

    double aim_yaw;
    double aim_pitch;
    double speed;
    double bullet_flight_time;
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
    //在伪状态机中选择打四块还是打两块
    bool ranged_gimbal_follow_target = false;
    //云台是否需要等待
    bool is_waiting_for_target = false;
    bool is_new_or_old = true; // 是否使用新弹道计算方法
    // 击打中间和跟随的转速阈值
    double spinning_speed_threshold_up = 4.0*M_PI;
    // 击打中间和跟随的转速阈值
    double spinning_speed_threshold_down = 3.8*M_PI;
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
    // 轨迹规划
    bool is_use_trajectory_plan = false;

    double max_tracker_dist = 7.0;
    double hight_shoot_dist = 5.0;
    int change_threshold_up = 4;
    int change_threshold_down = 1;
    double speed_four_or_two_up = 3.1*M_PI;
    double speed_four_or_two_down = 3.0*M_PI;
    double speed_threshold_up = 2.094;
    double speed_threshold_down = 1.047;
  };

  struct PlanParams
  {
    // 云台最大角加速度
    double yaw_ddot_limit = 110.0;
    double pitch_ddot_limit = 50.0;
    int plan_horizon = 60;
    double plan_dt = 0.005;
    double open_fire_cost = 0.05;
    double cease_fire_cost = 0.05;
    double yaw_rotational_inertia = 0.017464;
    double pitch_rotational_inertia = 0.017464;
    double yaw_motor_torque_constant = 0.741;
    double pitch_motor_torque_constant = 0.741;
  };

  struct ArmorInfo
  {
    double armor_bullet_flight_time{};
    double aim_pitch{};
    double aim_yaw{};
    double aim_yaw_dot{};
    Eigen::Vector3d aim_position{}; // 瞄准的虚拟点
    rm_msg::SpinningState hit_state{};
    rclcpp::Time hit_stamp{0, 0, RCL_ROS_TIME};
    int armor_id{};
    int is_in_fire_range{};
    double shoot_angle{};
    double armor_angle{};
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
    SPINNING_MODEL,
    EMPTY
  };

public:
  explicit FireControlNode(const rclcpp::NodeOptions & options);

private:
  Eigen::Vector<double, 6> state{0,0,0,0,0,0};
  //云台pitch数据
  std::vector<std::vector<GimbalInformation>> select_pitch{};
  //轨迹规划中拼接完成后的完整曲线
  std::vector<std::vector<GimbalInformation>> all_yaw{};
  //轨迹规划中用来储存上次yaw曲线用的曲线
  std::vector<std::vector<GimbalInformation>> ready_tr_yaw{};
  //获取角度开始时间             
  rclcpp::Time getyawstart_time; 
  //下一块装甲板id
  int next_armor_id = 0;
  //用来对比的id
  int compare_id = 0;
  //轨迹规划用来进行开火判断
  int select_id = -1;
  //存储轨迹规划结束的时间
  double compare_trtime;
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
  bool has_target_this_frame_ = false;
  rclcpp::Time last_rune_fire_time_;
  rclcpp::Time last_rune_track_time_;
  rclcpp::Time rune_track_start_time_;
  
  TrackerModelType model_type = TrackerModelType::CV_MODEL;

  ShootEvaluationParams shoot_params_;
  ShootFrequency shoot_freq_;
  PlanParams plan_params_;

  rclcpp::CallbackGroup::SharedPtr send_serial_group_ =
    create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  rclcpp::Subscription<rm_msg::TrackedUnits>::SharedPtr               sub_tracker_units_;
  rclcpp::Subscription<rm_msg::TrackedSpinningUnits>::SharedPtr       sub_tracker_spinning_units_;
  rclcpp::Subscription<rm_msg::TrackedSpinningUnits>::SharedPtr       sub_tracker_outpost_spinning_units_;
  rclcpp::Subscription<rm_msg::TrackedRune>::SharedPtr                sub_tracker_rune_units_;
  rclcpp::Publisher<drivers_interfaces::msg::SerialData>::SharedPtr   send_serial_data_;
  rclcpp::Subscription<rm_msg::InvincibleState>::SharedPtr            sub_invincible_state_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr sub_left_camera_units_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr sub_right_camera_units_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr sub_back_camera_units_;
  rclcpp::TimerBase::SharedPtr control_gimbal_timer_;
  rclcpp::TimerBase::SharedPtr update_param_timer_;
  rclcpp::TimerBase::SharedPtr sentry_feel_timer_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_{nullptr};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf2_static_broadcaster_;

  rm_msg::TrackedUnits                    linear_target_status_;
  std::array<std::deque<rclcpp::Time>, 8> linear_chi_change_time_;
  rm_msg::TrackedSpinningUnits            spinning_target_status_;
  rm_msg::TrackedRune                     rune_target_status_;
  rm_msg::Units                           left_camera_units_;
  rm_msg::Units                           right_camera_units_;
  rm_msg::Units                           back_camera_units_;
  using BulletSolveType = BulletSolve<double>;
  std::shared_ptr<BulletSolveType>        bullet_solve_;
  BulletSolveType::BulletSolveParams      bullet_params;

  std::unique_ptr<Planner> yaw_planner_{nullptr};
  std::unique_ptr<Planner> pitch_planner_{nullptr};

  std::array<std::vector<GimbalTrajPoint>, 8> gimbal_traj_points_;
  std::array<std::vector<GimbalTrajPoint>, 8> last_gimbal_traj_points_;
  rclcpp::Time                                last_use_plan_stamp_{0, 0, RCL_ROS_TIME};

  void tracked_linear_unitsCallback(const rm_msg::TrackedUnits::ConstSharedPtr& units);
  void tracked_spinning_unitsCallback(const rm_msg::TrackedSpinningUnits::ConstSharedPtr& spinning_units);

  void tracked_outpost_spinning_unitsCallback(const rm_msg::TrackedSpinningUnits::ConstSharedPtr& outpost_spinning_units);
  void tracked_rune_unitsCallback(const rm_msg::TrackedRune::ConstSharedPtr& rune_units);
  void invincible_stateCallback(const rm_msg::InvincibleState::ConstSharedPtr& invincible_states);
  void left_camera_callback(const rm_msg::Units& units);
  void right_camera_callback(const rm_msg::Units& units);
  void back_camera_callback(const rm_msg::Units& units);
  void updateLockId();
  
  void getGimbalYaw(const Eigen::Vector3d &aim_position,SpinResultUnit &result);
  TrackerModelType chooseTrackerModel(const FireControlNode::LinearResultUnit& linear_target, const FireControlNode::SpinResultUnit& spinning_target);
  void getTargetState4SpinningModel(EulerAngle& target_gimbal, const FireControlNode::SpinResultUnit& spinning_target);
  void updateTargetFromCVModel(const FireControlNode::LinearResultUnit& linear_target, const EulerAngle& now_gimbal, EulerAngle& target_gimbal, DownloadCMD_1& send_packet,  FireControlNode::FireCommand& fire_command);
  void updateTargetFromSpinningModel(FireControlNode::SpinResultUnit& spinning_target,const EulerAngle& now_gimbal, EulerAngle& target_gimbal,  DownloadCMD_1& send_packet, FireControlNode::FireCommand& fire_command);

  void doPlan(const rm_msg::TrackedSpinningUnits& spinning_units);
  void doUnitPlan(const rm_msg::TrackedSpinningUnit& spinning_unit, std::vector<GimbalTrajPoint>& traj_points, std::vector<GimbalTrajPoint>& last_traj_points);
  ArmorInfo getArmorInfo(const rclcpp::Time& plan_stamp, const autoaim_sys_interfaces::msg::SpinningState& plan_state, int use_skip, int armor_count);
  SpinResultUnit computePlanSpinningAim();
  void updateTargetFromSpinningModel_MPC(FireControlNode::SpinResultUnit& spinning_target,const EulerAngle& now_gimbal, EulerAngle& target_gimbal,  DownloadCMD_1& send_packet, FireControlNode::FireCommand& fire_command);
  GimbalTrajPoint interpolateTrajPoint(const rclcpp::Time& query_time, std::size_t traj_index) const
  {
    if (traj_index >= gimbal_traj_points_.size()) {
      return {};
    }

    const auto& traj = gimbal_traj_points_.at(traj_index);
    const auto& first_point = traj.front();
    const auto& last_point = traj.back();

    if (query_time <= first_point.stamp) {
      return first_point;
    }

    if (query_time >= last_point.stamp) {
      return last_point;
    }

    const auto right_it = std::lower_bound(
      traj.begin(), traj.end(), query_time,
      [](const GimbalTrajPoint& point, const rclcpp::Time& time) {
        return point.stamp < time;
      });

    if (right_it == traj.begin()) {
      return *right_it;
    }

    if (right_it == traj.end()) {
      return traj.back();
    }

    const auto& right_point = *right_it;
    const auto& left_point = *(right_it - 1);
    const double total_dt = (right_point.stamp - left_point.stamp).seconds();

    if (std::abs(total_dt) < 1e-9) {
      return left_point;
    }

    const double ratio = (query_time - left_point.stamp).seconds() / total_dt;
    GimbalTrajPoint result{};
    result.stamp = query_time;
    result.yaw = left_point.yaw + (right_point.yaw - left_point.yaw) * ratio;
    result.origin_yaw = left_point.origin_yaw + (right_point.origin_yaw - left_point.origin_yaw) * ratio;
    result.pitch = left_point.pitch + (right_point.pitch - left_point.pitch) * ratio;
    result.origin_pitch = left_point.origin_pitch + (right_point.origin_pitch - left_point.origin_pitch) * ratio;
    result.yaw_dot = left_point.yaw_dot + (right_point.yaw_dot - left_point.yaw_dot) * ratio;
    result.yaw_ddot = left_point.yaw_ddot + (right_point.yaw_ddot - left_point.yaw_ddot) * ratio;
    result.pitch_dot = left_point.pitch_dot + (right_point.pitch_dot - left_point.pitch_dot) * ratio;
    result.pitch_ddot = left_point.pitch_ddot + (right_point.pitch_ddot - left_point.pitch_ddot) * ratio;
    result.open_fire = sampleTrajOpenFire(traj, query_time);
    
    return result;
  }

  int sampleTrajOpenFire(const std::vector<GimbalTrajPoint>& traj, const rclcpp::Time& query_time) const
  {
    const auto& first_point = traj.front();
    const auto& last_point = traj.back();

    if (query_time <= first_point.stamp) {
      return first_point.open_fire;
    }

    if (query_time >= last_point.stamp) {
      return last_point.open_fire;
    }

    const auto right_it = std::lower_bound(
      traj.begin(), traj.end(), query_time,
      [](const GimbalTrajPoint& point, const rclcpp::Time& time) {
        return point.stamp < time;
      });

    if (right_it == traj.begin()) {
      return right_it->open_fire;
    }

    return (right_it - 1)->open_fire;
  }

  using getLockIdFunction = std::function<int(int, const rclcpp::Time&, const rm_msg::TrackedUnits&, const rm_msg::TrackedSpinningUnits&)>;
  const std::unordered_map<RobotType, getLockIdFunction> getLockIdFunctionMap_ = {
    {RobotType::UnKnown,  [this](auto... args) { return getLockIdForInfantry(args...); }},
    {RobotType::Sentry,   [this](auto... args) { return getLockIdForSentry(args...); }},
    {RobotType::Hero,     [this](auto... args) { return getLockIdForHero(args...); }},
    {RobotType::Infantry, [this](auto... args) { return getLockIdForInfantry(args...); }},
    {RobotType::AirRobot, [this](auto... args) { return getLockIdForInfantry(args...); }}
  };
  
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

  LinearResultUnit computeLinearAim();
  SpinResultUnit computeSpinningAim();
  RuneResultUnit computeRuneAim();
  void controlGimbalCallback();
  void feelGimbalCallback();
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
  EulerAngle getAllowableRange(double aim_target_distance, ArmorSize armor_size);
  bool isGimbalOrientationInAllowableRange(
    double aim_target_distance,
    EulerAngle expect_orientation,
    EulerAngle gimbal_orientation,
    ArmorSize armor_size);
  bool isGimbalOrientationInAllowableRange(
    EulerAngle expect_orientation,
    EulerAngle gimbal_orientation,
    EulerAngle angle_range);

  EulerAngle getGimbalEulerAngle();
  EulerAngle Quaterniond2EulerAngle(const Eigen::Quaterniond & q);

  // unused
  [[maybe_unused]]double getGimbalDist(const rm_msg::TrackedUnit & tracked_unit);
  // unused
  [[maybe_unused]]double getGimbalForwardDist(const rm_msg::TrackedUnit & tracked_unit);

  // debug
  rclcpp::Publisher<autoaim_sys_interfaces::msg::FireControlDebug>::SharedPtr pub_debug_msg_;
  autoaim_sys_interfaces::msg::FireControlDebug debug_msg_;
  
  static constexpr double rad2deg(double rad) noexcept
  {
    constexpr double RAD_TO_DEG = 180.0 / M_PI;
    return rad * RAD_TO_DEG;
  }
  static constexpr double deg2rad(double deg) noexcept
  {
    constexpr double DEG_TO_RAD = M_PI / 180.0;
    return deg * DEG_TO_RAD;
  }
  static constexpr double std_rad(double angle) noexcept
  {
    const double result = std::fmod(angle + M_PI, 2.0 * M_PI);
    if (result <= 0.0) return result + M_PI;
    return result - M_PI;
  }

  static inline rm_msg::TargetState updateLinearStatus(
    const rm_msg::TargetState& status, const double dt) noexcept
  {
    auto s = status;
    s.x += s.dx * dt;
    s.y += s.dy * dt;
    s.z += s.dz * dt;
    return s;
  }
  static inline rm_msg::SpinningState updateSpinStatus(
    const rm_msg::SpinningState& status, const double dt) noexcept
  {
    auto s = status;
    s.center_x += s.center_dx * dt;
    s.center_y += s.center_dy * dt;
    s.center_z += s.center_dz * dt;
    s.z1       += s.center_dz * dt;
    s.z2       += s.center_dz * dt;
    s.theta    += s.dtheta * dt;
    s.theta    = std_rad(s.theta);
    return s;
  }

  constexpr std::string_view trim(std::string_view sv)
  {
    const auto first = sv.find_first_not_of(" \t\n\r");
    if (first == std::string_view::npos) return {};
    const auto last = sv.find_last_not_of(" \t\n\r");
    return sv.substr(first, last - first + 1);
  }

  template <auto V>
  constexpr std::string getEnumValueNameString()
  {
    return std::string(getEnumValueNameStringView<V>());
  }

  template <auto V>
  constexpr std::string_view getEnumValueNameStringView()
  {
    static_assert(std::is_enum_v<decltype(V)>, "Template parameter must be an enum value");
    return extract_enum_name<V>();
  }

  template <auto V>
  constexpr std::string_view extract_enum_name()
  {
    std::string_view pretty_function = __PRETTY_FUNCTION__;
#if defined(__clang__) || defined(__GNUC__)
    constexpr std::string_view prefix = "[with ";
    const size_t prefix_pos = pretty_function.find(prefix);
    if (prefix_pos == std::string_view::npos) return {};
    
    const size_t end_bracket = pretty_function.find(']', prefix_pos);
    if (end_bracket == std::string_view::npos) return {};
    
    std::string_view args_str = pretty_function.substr(
        prefix_pos + prefix.size(),
        end_bracket - (prefix_pos + prefix.size())
    );
        
    size_t start = 0;
    // split args_str by ';'
    while (start < args_str.size())
    {
      size_t semicolon_pos = args_str.find(';', start);
      std::string_view param = trim(args_str.substr(
        start,
        (semicolon_pos == std::string_view::npos) ? args_str.size() - start : semicolon_pos - start
      ));
      
      // 更新start位置
      start = (semicolon_pos == std::string_view::npos) ? args_str.size() : semicolon_pos + 1;
      
      // 分割参数名和值
      size_t equal_pos = param.find('=');
      if (equal_pos == std::string_view::npos) continue;
      
      std::string_view name = trim(param.substr(0, equal_pos));
      std::string_view value = trim(param.substr(equal_pos + 1));
      
      // split name and value
      if (name == "auto V")
      {
        size_t last_colon = value.rfind("::");
        return (last_colon == std::string_view::npos) ? value : value.substr(last_colon + 2);
      }
    }
#elif defined(_MSC_VER)
    constexpr std::string_view prefix = "extract_enum_name<";
    const size_t prefix_pos = pretty_function.find(prefix);
    if (prefix_pos == std::string_view::npos) return {};
    
    const size_t start_pos = prefix_pos + prefix.size();
    const size_t end_pos = pretty_function.find('>', start_pos);
    if (end_pos == std::string_view::npos) return {};
    
    std::string_view value = trim(pretty_function.substr(start_pos, end_pos - start_pos));
    
    size_t last_colon = value.rfind("::");
    return (last_colon == std::string_view::npos) ? value : value.substr(last_colon + 2);
#else
#endif
        
    return {};
  }
};
}  // namespace rm

#endif  //FIRE_CONTROL_PACKAGE__FIRE_CONTROL_NODE_HPP_