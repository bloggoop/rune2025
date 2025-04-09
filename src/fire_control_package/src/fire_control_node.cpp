#include "fire_control_package/fire_control_node.hpp"
#include <bitset>
namespace rm
{
FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Fire Control Node start...");
  RCLCPP_WARN(this->get_logger(), "ROBOT ID is %d", ROBOT_TYPE);

  declareParams();
  updateParams();
  checkParams();
  
  bullet_solve_ = std::make_shared<BulletSolve>();

  sub_tracker_units_ =
    this->create_subscription<rm_msg::TrackedUnits>(
      "/tracker/cv_model/odom_tracked_units",
      rclcpp::SensorDataQoS(),
      std::bind(
        &FireControlNode::tracked_linear_unitsCallback,
        this,
        std::placeholders::_1));
  sub_tracker_spinning_units_ =
    this->create_subscription<rm_msg::TrackedSpinningUnits>(
      "/tracker/normal_spinning_model/odom_tracked_units",
      rclcpp::SensorDataQoS(),
      std::bind(&FireControlNode::tracked_spinning_unitsCallback,
        this,
        std::placeholders::_1));
  sub_tracker_balance_spinning_units_ =
    this->create_subscription<rm_msg::TrackedSpinningUnits>(
      "/tracker/balance_spinning_model/odom_tracked_units",
      rclcpp::SensorDataQoS(),
      std::bind(
        &FireControlNode::tracked_balance_spinning_unitsCallback,
        this,
        std::placeholders::_1));
  
  sub_tracker_outpost_spinning_units_ =
    this->create_subscription<rm_msg::TrackedSpinningUnits>(
      "/tracker/outpost_spinning_model/odom_tracked_units",
      rclcpp::SensorDataQoS(),
      std::bind(&FireControlNode::tracked_spinning_unitsCallback,
      this,
      std::placeholders::_1));
  
  sub_tracker_rune_units_ =
    this->create_subscription<rm_msg::TrackedRune>(
      "/rune/tracker/target",
      rclcpp::SensorDataQoS(),
      std::bind(&FireControlNode::tracked_rune_unitsCallback,
      this,
      std::placeholders::_1));
  if constexpr (ROBOT_TYPE == 0)
  {
    sub_invincible_state_ = 
    this->create_subscription<rm_msg::InvincibleState>(
        "/information/invincible_state",
        rclcpp::SensorDataQoS(),
        std::bind(&FireControlNode::invincible_stateCallback,
        this,
        std::placeholders::_1));  
    is_invincible.fill(false);
  }
  using namespace std::chrono_literals;
  control_gimbal_timer_ =
    this->create_wall_timer(10ms, std::bind(&FireControlNode::controlGimbalCallback, this));
  update_param_timer_ =
    this->create_wall_timer(500ms, std::bind(&FireControlNode::updateParams, this));

  rclcpp::PublisherOptions send_options;
  send_options.callback_group = send_serial_group_;
  send_serial_data_ = this->create_publisher<drivers_interfaces::msg::SerialData>(
    "/driver/serial/send", 10, send_options);

  pub_debug_msg_ =
    this->create_publisher<autoaim_sys_interfaces::msg::FireControlDebug>("debug/fire_control", 10);
  // TF2
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_buffer_->setUsingDedicatedThread(true);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  tf2_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf2_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
}

FireControlNode::LinearResultUnit FireControlNode::computeLinearAim()
{
  // Protect
  if (id_lock_ == -1) return LinearResultUnit();
  if (linear_target_status_.tracked_units.empty()) return LinearResultUnit();
  if (!linear_target_status_.tracked_units.at(id_lock_).is_tracked) return LinearResultUnit();

  LinearResultUnit result;
  /*
    {x}_state, {x}_stamp: x时刻的状态和时间戳
      observe: 观测时刻
      now:     当前时刻
      hit:     击中时刻
  */
  result.observe_state = linear_target_status_.tracked_units.at(id_lock_).tracked_armor.target_state;
  result.observe_stamp = linear_target_status_.tracked_units.at(id_lock_).header.stamp;
  
  result.now_stamp = this->now();
  const double observe_2_now = (result.now_stamp - result.observe_stamp).seconds();
  result.now_state = updateLinearStatus(result.observe_state, observe_2_now);

  constexpr int steps_num = 3; // 弹道解算迭代次数
  for (int step = 0; step < steps_num; ++step)
  {
    result.hit_state = updateLinearStatus(
      result.now_state,
      shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time + result.bullet_flight_time);

    const auto& s = result.hit_state;
    const double horizontal_dist = std::sqrt(s.x*s.x + s.y*s.y);
    result.aim_pitch = bullet_solve_->bulletCompensation(
      horizontal_dist,
      s.z,
      0,
      shoot_params_.bullet_speed,
      result.bullet_flight_time);
  }
  
  result.hit_stamp =
    result.now_stamp +
    rclcpp::Duration::from_seconds(
      result.bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time);
  result.aim_yaw = std::atan2(result.hit_state.y, result.hit_state.x);
  result.is_ok = true;

  return result;
}
FireControlNode::SpinResultUnit FireControlNode::computeSpinningAim()
{
  // Protect
  if (id_lock_ == -1) return SpinResultUnit();
  if (spinning_target_status_.tracked_units.empty()) return SpinResultUnit();
  if (!spinning_target_status_.tracked_units.at(id_lock_).is_tracked) return SpinResultUnit();

  SpinResultUnit result;
  const auto trackType = spinning_target_status_.tracked_units.at(id_lock_).unit_type;
  result.observe_state = spinning_target_status_.tracked_units.at(id_lock_).spinning_state;
  result.observe_stamp = spinning_target_status_.tracked_units.at(id_lock_).header.stamp;

  result.now_stamp = this->now();
  const double observe_2_now = (result.now_stamp - result.observe_stamp).seconds();
  // 先存陀螺状态, 等后面选择装甲板后会修改为只包含该装甲板的状态
  result.now_state = updateSpinStatus(result.observe_state, observe_2_now);

  {  // 粗预测
    const double now_2_fire = shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
    const auto fire_state = updateSpinStatus(result.now_state, now_2_fire);

    const double horizontal_center_dist = std::sqrt(
      fire_state.center_x * fire_state.center_x +
      fire_state.center_y * fire_state.center_y);
    bullet_solve_->bulletCompensation(
      horizontal_center_dist,
      fire_state.z1,
      0,
      shoot_params_.bullet_speed,
      result.bullet_flight_time);
  }
  {  // 选择装甲板
    Eigen::Vector<double, 5> armor[4];
    int armor_cnt = 0;
    int armor_aim_idx = -1;

    const double now_2_hit = shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time + result.bullet_flight_time;
    result.hit_state = updateSpinStatus(result.now_state, now_2_hit);

    const auto getArmor = [&result](double angle, double z, double r, double orgAngle)
    {
      r = std::clamp(r, 0., 1.);
      return Eigen::Vector<double, 5>(
        result.hit_state.center_x - r * std::cos(angle),
        result.hit_state.center_y - r * std::sin(angle),
        z,
        r,
        orgAngle);
    };
    if (
      trackType == "Hero" ||
      trackType == "Engineer" ||
      trackType == "Sentry" ||
      trackType == "ODWInfantry")
    {
      armor_cnt = 4;
      armor[0] = getArmor(result.hit_state.theta,            result.hit_state.z1, result.hit_state.r1, result.now_state.theta);
      armor[1] = getArmor(result.hit_state.theta + M_PI / 2, result.hit_state.z2, result.hit_state.r2, result.now_state.theta + M_PI / 2);
      armor[2] = getArmor(result.hit_state.theta + M_PI,     result.hit_state.z1, result.hit_state.r1, result.now_state.theta + M_PI);
      armor[3] = getArmor(result.hit_state.theta - M_PI / 2, result.hit_state.z2, result.hit_state.r2, result.now_state.theta - M_PI / 2);
    }
    if (trackType == "BalanceInfantry")
    {
      armor_cnt = 2;
      armor[0] = getArmor(result.hit_state.theta,        result.hit_state.center_z, result.hit_state.r1, result.now_state.theta);
      armor[1] = getArmor(result.hit_state.theta + M_PI, result.hit_state.center_z, result.hit_state.r1, result.now_state.theta + M_PI);
    }
    if (trackType == "Outpost")
    {
      armor_cnt = 3;
      armor[0] = getArmor(result.hit_state.theta,                result.hit_state.center_z, result.hit_state.r1, result.now_state.theta);
      armor[1] = getArmor(result.hit_state.theta + M_PI * 2 / 3, result.hit_state.center_z, result.hit_state.r1, result.now_state.theta + M_PI * 2 / 3);
      armor[2] = getArmor(result.hit_state.theta - M_PI * 2 / 3, result.hit_state.center_z, result.hit_state.r1, result.now_state.theta - M_PI * 2 / 3);
    }

    // TODO: 待查
    // 该功能存在问题, 暂时注释掉
    // if (result.hit_state.dtheta > M_PI)  // 如果转速很高, 考虑使用转向本车的装甲板
    // {
    //   for (int armor_id = 0; armor_id < armor_cnt; ++armor_id)
    //   {
    //     Eigen::Vector2d odom_2_center(result.hit_state.center_x, result.hit_state.center_y);
    //     const Eigen::Vector2d odom_2_armor(armor[armor_id][0], armor[armor_id][1]);
    //     Eigen::Vector2d armor_2_center = (odom_2_center - odom_2_armor).normalized();
    //     odom_2_center.normalize();
    //     armor_2_center.normalize();

    //     const double dot = odom_2_center.dot(armor_2_center);
    //     const double cross = odom_2_center[0] * armor_2_center[1] - odom_2_center[1] * armor_2_center[0];

    //     if (dot < 0) continue;

    //     const double allow_angle_range = deg2rad(55);
    //     const double sin_allow_angle_range = std::sin(allow_angle_range);
    //     if (result.hit_state.dtheta > 0)
    //     {
    //       if (-1 <= cross && cross <= sin_allow_angle_range)
    //       {
    //         armor_aim_idx = armor_id;
    //         break;
    //       }
    //     }
    //     else
    //     {
    //       if (-sin_allow_angle_range <= cross && cross <= 1)
    //       {
    //         armor_aim_idx = armor_id;
    //         break;
    //       }
    //     }
    //   }
    // }
    if (/* result.hit_state.dtheta < M_PI ||  */armor_aim_idx == -1)
    {  // 转速很慢或者匹配不到转过来的装甲板
      double min_dist = std::numeric_limits<double>::infinity();
      int min_dist_id = -1;
      for (int armor_id = 0; armor_id < armor_cnt; ++armor_id)
      {
        const double armor_x = armor[armor_id][0];
        const double armor_y = armor[armor_id][1];
        const double armor_z = armor[armor_id][2];
        const double sq_dist = armor_x*armor_x + armor_y*armor_y;
        if (sq_dist < min_dist)
        {
          min_dist = sq_dist;
          min_dist_id = armor_id;
        }
      }
      armor_aim_idx = min_dist_id;
    }

    if (armor_aim_idx == -1)
    {
      RCLCPP_INFO(this->get_logger(), "no match aim idx");
      return SpinResultUnit();
    }

    // 使用选择得到的装甲板信息进行解算
    result.aim_armor_now_state = result.now_state;
    result.aim_armor_now_state.z1 = armor[armor_aim_idx][2];
    result.aim_armor_now_state.r1 = armor[armor_aim_idx][3];
    result.aim_armor_now_state.theta = armor[armor_aim_idx][4];
    
    debug_msg_.aim_shoot_id = armor_aim_idx;
  }
  Eigen::Vector3d aim_position{}; // 瞄准的虚拟点
  constexpr int steps_num = 2;
  for (int step = 0; step < steps_num; ++step)
  {
    const double now_2_hit = result.bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
    result.aim_armor_hit_state = updateSpinStatus(result.aim_armor_now_state, now_2_hit);

    const auto& s = result.aim_armor_hit_state;
    aim_position.x() = s.center_x - s.r1 * cos(s.theta);
    aim_position.y() = s.center_y - s.r1 * sin(s.theta);
    aim_position.z() = s.z1;

    const double horizontal_dist = std::sqrt(aim_position.x()*aim_position.x() + aim_position.y()*aim_position.y());
    result.aim_pitch = bullet_solve_->bulletCompensation(
      horizontal_dist, aim_position.z(), 0, shoot_params_.bullet_speed, result.bullet_flight_time);
  }
  // debug
  {
    debug_msg_.aim_x = aim_position.x();
    debug_msg_.aim_y = aim_position.y();
    debug_msg_.aim_z = aim_position.z();
    debug_msg_.aim_yaw = result.aim_armor_hit_state.theta;
  }
  
  // 计算该装甲板朝向与射击路线的角度
  Eigen::Vector2d tarVec(result.aim_armor_hit_state.center_x, result.aim_armor_hit_state.center_y);
  Eigen::Vector2d armorVec(aim_position.x(), aim_position.y());
  armorVec = tarVec - armorVec;
  tarVec.normalize(), armorVec.normalize();
  const double rltA = acos(tarVec.dot(armorVec));

  result.is_ok = true;
  result.hit_stamp =
    result.now_stamp +
    rclcpp::Duration::from_seconds(
      result.bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time);

  result.relativeAngle = rltA;
  result.aim_yaw = std::atan2(aim_position.y(), aim_position.x());
  return result;
}
FireControlNode::RuneResultUnit FireControlNode::computeRuneAim()
{
  // Protect
  if (!rune_target_status_.is_tracked) return RuneResultUnit();
  
  RuneResultUnit result;

  result.hit_state = rune_target_status_.target_state;
  result.observe_stamp = rune_target_status_.header.stamp;
  result.rune_type = autoaim_mode_;

  result.aim_yaw = std::atan2(result.hit_state.y, result.hit_state.x);

  const auto& s = result.hit_state;
  const double horizontal_dist = std::sqrt(s.x*s.x + s.y*s.y);
  result.aim_pitch = bullet_solve_->bulletCompensation(
    horizontal_dist,
    s.z,
    0,
    shoot_params_.bullet_speed,
    result.bullet_flight_time);
  result.is_ok = true;

  return result;
}

void FireControlNode::controlGimbalCallback()
{
  // Publish Debug
  {
    pub_debug_msg_->publish(debug_msg_);
  }
  updateLockId();

  // 火控指令
  FireCommand fire_command = FireCommand::WAIT_COMMAND;

  // 姿态指令
  const EulerAngle now_gimbal_orientation = getGimbalEulerAngle(); // 云台的当前姿态
  {
    debug_msg_.gimbal_yaw = rad2deg(now_gimbal_orientation.yaw);
    debug_msg_.gimbal_pitch = rad2deg(now_gimbal_orientation.pitch);
  }
  EulerAngle target_gimbal_orientation = now_gimbal_orientation; // 云台的目标姿态

  // Send DownLoad
  DownloadCMD_1 send_packet;
  drivers_interfaces::msg::SerialData serial_data;
  
  autoaim_mode_ = this->get_parameter("autoaim_mode").as_string();
  if (autoaim_mode_ == "normal" || autoaim_mode_ == "autoaim")
  {
    const auto linear_target = computeLinearAim();
    const auto spinning_target = computeSpinningAim();

    // 判断使用的Tracker模型
    if (spinning_target.is_ok == false && linear_target.is_ok == false) // 两个滤波器都没有对应编号的装甲板数据
    {
      id_lock_ = -1;
      model_type = TrackerModelType::CV_MODEL;
      sendHealthCheck();
      return;
    }
    if (spinning_target.is_ok == true && linear_target.is_ok == false) model_type = TrackerModelType::SPINNING_MODEL;
    if (spinning_target.is_ok == false && linear_target.is_ok == true) model_type = TrackerModelType::CV_MODEL;
    if (spinning_target.is_ok == true && linear_target.is_ok == true) // 两个滤波器都有对应编号的装甲板数据
    {
      const double spinSpeed = std::abs(spinning_target.aim_armor_hit_state.dtheta);
      const int recentLinearChangeCnt = linear_chi_change_time_.at(id_lock_).size();
      bool isCVModel = (model_type == TrackerModelType::CV_MODEL);
      if (
        recentLinearChangeCnt >= (isCVModel? shoot_params_.change_threshold_up :shoot_params_.change_threshold_down) &&
        spinSpeed >= (isCVModel ? shoot_params_.speed_threshold_up : shoot_params_.speed_threshold_down))
      {
        model_type = TrackerModelType::SPINNING_MODEL;
      }
      else 
      {
        model_type = TrackerModelType::CV_MODEL;
      }
    }

    // 根据使用的Tracker模型进行火控
    if (model_type == TrackerModelType::SPINNING_MODEL)
    {
      target_gimbal_orientation.pitch = spinning_target.aim_pitch;
      target_gimbal_orientation.yaw = spinning_target.aim_yaw;

      const double aim_armor_yaw = spinning_target.aim_yaw;
      
      const double aim_center_yaw = std::atan2(
        spinning_target.aim_armor_hit_state.center_y,
        spinning_target.aim_armor_hit_state.center_x);
      
      // 装甲板大小 "Small" "Big"
      const std::string aim_armor_size = spinning_target_status_.tracked_units.at(id_lock_).armor_size;

      const double aim_target_horizontal_dist =
        std::sqrt(
          spinning_target.aim_armor_hit_state.center_x * spinning_target.aim_armor_hit_state.center_x +
          spinning_target.aim_armor_hit_state.center_y * spinning_target.aim_armor_hit_state.center_y);

      if constexpr (ROBOT_TYPE == 0)
      {
        if (id_lock_ == 0 || id_lock_ == 5 || id_lock_ == 1)
        {
          target_gimbal_orientation.yaw = aim_armor_yaw;
        }
      }
      else if constexpr (ROBOT_TYPE == 1)
      {
        const auto [yaw_offset, pitch_offset] = getBigBulletOffset(
          spinning_target.aim_armor_hit_state.dtheta,
          aim_target_horizontal_dist);
        
        target_gimbal_orientation.yaw += deg2rad(yaw_offset);
        target_gimbal_orientation.pitch += deg2rad(pitch_offset);
      }

      const bool is_gimbal_orientation_in_allowable_range =
        isGimbalOrientationInAllowableRange(
          aim_target_horizontal_dist,
          target_gimbal_orientation,
          now_gimbal_orientation,
          (aim_armor_size == "Small") ? ArmorSize::SMALL : ArmorSize::BIG);
      
      shoot_params_.gimbal_follow_target = (std::abs(spinning_target.hit_state.dtheta) > shoot_params_.spinning_speed_threshold) ? false : true;
      target_gimbal_orientation.yaw = shoot_params_.gimbal_follow_target ? aim_armor_yaw : aim_center_yaw;
      debug_msg_.is_gimbal_follow = shoot_params_.gimbal_follow_target;

      const auto tracker_stamp = spinning_target_status_.tracked_units.at(id_lock_).header.stamp;
      const double target_valid_time = (this->now() - tracker_stamp).seconds();
      const bool is_target_valid_time_in_range =
        target_valid_time < shoot_params_.target_valid_for_fire_time;

      const bool is_relative_angle_in_range = spinning_target.relativeAngle < deg2rad(55);

      const bool is_bullet_flight_time_in_range =
        spinning_target.bullet_flight_time < shoot_params_.max_bullet_flight_time;

      if (
        is_gimbal_orientation_in_allowable_range &&
        is_target_valid_time_in_range &&
        is_relative_angle_in_range &&
        is_bullet_flight_time_in_range)
      {
        fire_command = FireCommand::OPEN_FIRE;
      }

      const auto& dist_s = spinning_target.aim_armor_hit_state;
      const double dist = std::sqrt(
        dist_s.center_x*dist_s.center_x+
        dist_s.center_y*dist_s.center_y+
        dist_s.center_z*dist_s.center_z
      );
      if (dist < shoot_params_.hight_shoot_dist)
      {
        send_packet.shoot_frequency = static_cast<uint8_t>(shoot_freq_.max);
      }
      else
      {
        send_packet.shoot_frequency = static_cast<uint8_t>(shoot_freq_.mid);
      }
    }
    else if (model_type == TrackerModelType::CV_MODEL)
    {
      target_gimbal_orientation.yaw = linear_target.aim_yaw;
      target_gimbal_orientation.pitch = linear_target.aim_pitch;

      Eigen::Vector3d aim_armor_target{};
      {
        const auto s = linear_target_status_.tracked_units.at(id_lock_).tracked_armor.target_state;
        aim_armor_target.x() = s.x + s.dx * linear_target.bullet_flight_time;
        aim_armor_target.y() = s.y + s.dy * linear_target.bullet_flight_time;
        aim_armor_target.z() = s.z + s.dz * linear_target.bullet_flight_time;
      }

      // 装甲板大小 "Small" "Big"
      const std::string aim_armor_size = linear_target_status_.tracked_units.at(id_lock_).unit_type;

      const double aim_target_horizontal_dist =
        std::sqrt(aim_armor_target.x()*aim_armor_target.x() + aim_armor_target.y()*aim_armor_target.y());
      const bool is_gimbal_orientation_in_allowable_range =
        isGimbalOrientationInAllowableRange(
          aim_target_horizontal_dist,
          target_gimbal_orientation,
          now_gimbal_orientation,
          aim_armor_size == "Small" ? ArmorSize::SMALL : ArmorSize::BIG);

      const bool is_bullet_flight_time_in_range = linear_target.bullet_flight_time < shoot_params_.max_bullet_flight_time;

      const auto tracker_stamp = linear_target_status_.tracked_units.at(id_lock_).header.stamp;
      const double target_valid_time = (this->now() - tracker_stamp).seconds();
      const bool is_target_valid_time_in_range = target_valid_time < shoot_params_.target_valid_for_fire_time;

      if (
        is_gimbal_orientation_in_allowable_range &&
        is_bullet_flight_time_in_range &&
        is_target_valid_time_in_range)
      {
        fire_command = FireCommand::OPEN_FIRE;
      }

      const auto& dist_s = linear_target.hit_state;
      const double dist = std::sqrt(
        dist_s.x*dist_s.x+
        dist_s.y*dist_s.y+
        dist_s.z*dist_s.z
      );
      if (dist < shoot_params_.hight_shoot_dist)
      {
        send_packet.shoot_frequency = static_cast<uint8_t>(shoot_freq_.max);
      }
      else
      {
        send_packet.shoot_frequency = static_cast<uint8_t>(shoot_freq_.mid);
      }
    }
    else
    {
      RCLCPP_ERROR(this->get_logger(), "Unknown Model Type");
      return;
    }
  }
  else if (autoaim_mode_ == "small" || autoaim_mode_ == "big")
  {
    const auto rune_target = computeRuneAim();
    if (!rune_target.is_ok)
    {
      sendHealthCheck();
      return;
    }

    if (autoaim_mode_ == "big")
    {
      const double rune_yaw_offset = 0.0;
      const double rune_pitch_offset = 1.1;
      target_gimbal_orientation.yaw = rune_target.aim_yaw + deg2rad(rune_yaw_offset);
      target_gimbal_orientation.pitch = rune_target.aim_pitch + deg2rad(rune_pitch_offset);
    } else 
    {
      const double rune_pitch_offset = 1.0;
      target_gimbal_orientation.yaw = rune_target.aim_yaw;
      target_gimbal_orientation.pitch = rune_target.aim_pitch + deg2rad(rune_pitch_offset); 
    }

    //TODO: 打符不能像自瞄一样自动开火
    // const bool is_gimbal_orientation_in_allowable_range =
    //   isGimbalOrientationInAllowableRange(
    //     target_gimbal_orientation,
    //     now_gimbal_orientation,
    //     deg2rad(5.0),
    //     deg2rad(5.0));

    // if (is_gimbal_orientation_in_allowable_range)
    // {
    //   fire_command = FireCommand::OPEN_FIRE;
    // }

    fire_command = FireCommand::CEASE_FIRE;

      send_packet.shoot_frequency = static_cast<uint8_t>(4);
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown Autoaim Mode");
    return;
  }

  target_gimbal_orientation.yaw   += deg2rad(shoot_params_.yaw_offset);
  target_gimbal_orientation.pitch += deg2rad(shoot_params_.pitch_offset);
  
  {  // debug
    debug_msg_.expect_yaw = rad2deg(target_gimbal_orientation.yaw);
    debug_msg_.expect_pitch = rad2deg(target_gimbal_orientation.pitch);
    debug_msg_.tracker_model_type = static_cast<double>(model_type);
  }


  if (
    !std::isnormal(target_gimbal_orientation.yaw) ||
    !std::isnormal(target_gimbal_orientation.pitch))
  {
    RCLCPP_ERROR(
      this->get_logger(),
      "FC Error. yaw: %lf, pitch: %lf",
      target_gimbal_orientation.yaw, target_gimbal_orientation.pitch);
    return;
  }
  {  // 给移动一个限幅
    const auto [roll, pitch, yaw] = target_gimbal_orientation;
    Eigen::Vector2d tgYaw(cos(yaw), sin(yaw)), tgPitch(cos(pitch), sin(pitch));
    Eigen::Vector2d nwYaw(cos(now_gimbal_orientation.yaw), sin(now_gimbal_orientation.yaw));
    Eigen::Vector2d nwPitch(cos(now_gimbal_orientation.pitch), sin(now_gimbal_orientation.pitch));
    double yawdif = acos(tgYaw.dot(nwYaw));
    double pitchdif = acos(tgPitch.dot(nwPitch));
    if (nwYaw.x() * tgYaw.y() - nwYaw.y() * tgYaw.x() < 0) yawdif = -yawdif;
    if (nwPitch.x() * tgPitch.y() - nwPitch.y() * tgPitch.x() < 0) pitchdif = -pitchdif;

    if (abs(yawdif) > deg2rad(60) || abs(pitchdif) > deg2rad(30))
    {
      target_gimbal_orientation = now_gimbal_orientation;
    }
    else
    {
      yawdif = std::clamp(yawdif, deg2rad(-16.), deg2rad(16.));
      pitchdif = std::clamp(pitchdif, deg2rad(-11.), deg2rad(11.));
      target_gimbal_orientation.yaw = now_gimbal_orientation.yaw + yawdif;
      target_gimbal_orientation.pitch = now_gimbal_orientation.pitch + pitchdif;
      {
        auto& yaw = target_gimbal_orientation.yaw;
        if (M_PI < yaw) yaw -= 2 * M_PI;
        if (-M_PI > yaw) yaw += 2 * M_PI;
        auto& pitch = target_gimbal_orientation.pitch;
        if (M_PI < pitch) pitch -= 2 * M_PI;
        if (-M_PI > pitch) pitch += 2 * M_PI;
      }
    }
  }
  if constexpr (ROBOT_TYPE == 0)
  {
    if(is_invincible[(id_lock_ < 5) ? id_lock_ : (id_lock_-1)])
        fire_command = FireCommand::CEASE_FIRE;
  }
  send_packet.allow_shoot = (fire_command == FireCommand::OPEN_FIRE) ? 1U : 0U;

  debug_msg_.allow_shoot = send_packet.allow_shoot;
  
  send_packet.yaw = static_cast<float>(target_gimbal_orientation.yaw);
  send_packet.pitch = static_cast<float>(target_gimbal_orientation.pitch);
  send_packet.health_check = 1;
  send_packet.target_state = 1;
  send_packet.target_label = id_lock_ + 1U;

  // debug show on 操作手客户端
  {
    std::bitset<16> autoaim_debug;
    autoaim_debug.reset();
    autoaim_debug.set(0, fire_command == FireCommand::OPEN_FIRE);
    autoaim_debug.set(1, autoaim_mode_ == "autoaim");
    autoaim_debug.set(2, model_type == TrackerModelType::CV_MODEL);
    for (int unit_id = 0; unit_id < 8; ++unit_id)
    {
      autoaim_debug.set(3 + unit_id, spinning_target_status_.tracked_units.at(unit_id).is_tracked);
    }
    send_packet.autoaim_debug_show = static_cast<std::uint16_t>(autoaim_debug.to_ulong());
  }

  serial_data.cmd = 1;
  serial_data.data.resize(sizeof(send_packet));
  std::copy(
    reinterpret_cast<uint8_t *>(&send_packet),
    reinterpret_cast<uint8_t *>(&send_packet) + sizeof(send_packet), serial_data.data.begin());
  send_serial_data_->publish(serial_data);
}

void FireControlNode::sendHealthCheck()
{
  DownloadCMD_1 send_packet{};
  drivers_interfaces::msg::SerialData serial_data;
  send_packet.target_state = 0;
  send_packet.target_label = 0;
  send_packet.health_check = 1;
  // debug show on 操作手客户端
  {
    std::bitset<16> autoaim_debug;
    autoaim_debug.reset();
    autoaim_debug.set(1, autoaim_mode_ == "autoaim");
    for (int unit_id = 0; unit_id < 8; ++unit_id)
    {
      autoaim_debug.set(3 + unit_id, spinning_target_status_.tracked_units.at(unit_id).is_tracked);
    }
    send_packet.autoaim_debug_show = static_cast<std::uint16_t>(autoaim_debug.to_ulong());
  }
  serial_data.cmd = 1;
  serial_data.data.resize(sizeof(send_packet));
  std::copy(
    reinterpret_cast<uint8_t *>(&send_packet),
    reinterpret_cast<uint8_t *>(&send_packet) + sizeof(send_packet), serial_data.data.begin());
  send_serial_data_->publish(serial_data);
}

void FireControlNode::updateLockId()
{
  const auto now_stamp = this->now();

  // 更新卡方检验切换频率
  for(int unit_id = 0; unit_id < 8; ++unit_id)
  {
    while(!linear_chi_change_time_.at(unit_id).empty())
    {
      if((now_stamp - linear_chi_change_time_.at(unit_id).front()).seconds() > 2)
      {
        linear_chi_change_time_.at(unit_id).pop_front();
      }
      else
      {
        break;
      }
    }
  }

  auto& linear_state = linear_target_status_;
  auto& spinning_state = spinning_target_status_;

  // Prevent empty
  if (linear_state.tracked_units.empty() && spinning_state.tracked_units.empty()) return;

  // 更新追踪状态
  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    // Linear Model
    auto& linear_model_unit = linear_state.tracked_units.at(unit_id);
    const double linear_model_predict_time = (now_stamp - linear_model_unit.header.stamp).seconds();
    if (
      linear_model_unit.is_tracked &&
      linear_model_predict_time > shoot_params_.keep_look_time)
    {
      linear_model_unit.is_tracked = false;
    }

    // Spinning Model
    auto& spinning_model_unit = spinning_state.tracked_units.at(unit_id);
    const double spinning_model_predict_time = (now_stamp - spinning_model_unit.header.stamp).seconds();
    if (
      spinning_model_unit.is_tracked &&
      spinning_model_predict_time > shoot_params_.keep_look_time)
    {
      spinning_model_unit.is_tracked = false;
    }
  }

  // 根据不同的机器人类型选择不同的锁定策略
  static_assert(ROBOT_TYPE == 0 || ROBOT_TYPE == 1 || ROBOT_TYPE == 2, "Unknown ROBOT_TYPE");
  if constexpr (ROBOT_TYPE == 0)
  {
    id_lock_ = getLockIdForSentry(id_lock_, now_stamp, linear_state, spinning_state);
  }
  else if constexpr (ROBOT_TYPE == 1)
  {
    id_lock_ = getLockIdForHero(id_lock_, now_stamp, linear_state, spinning_state);
  }
  else if constexpr (ROBOT_TYPE == 2)
  {
    id_lock_ = getLockIdForInfantry(id_lock_, now_stamp, linear_state, spinning_state);
  }
  else
  {
    // TODO: Wait for compiler update fix.
    // static_assert(false, "Unknown ROBOT_TYPE");
  }
}

bool FireControlNode::isGimbalOrientationInAllowableRange(
  double aim_target_distance,
  EulerAngle expect_orientation,
  EulerAngle gimbal_orientation,
  ArmorSize armor_size)
{
  const auto [expect_roll, expect_pitch, expect_yaw] = expect_orientation;
  const auto [gimbal_roll, gimbal_pitch, gimbal_yaw] = gimbal_orientation;

  // TODO: 装甲板尺寸注意修改，以后使用参数服务器
  
  const double yaw_diff = std::abs(expect_yaw - gimbal_yaw);
  const double pitch_diff = std::abs(expect_pitch - gimbal_pitch);
  
  constexpr double ARMOR_HEIGHT_HALF = 125.0 / 2.0 / 1e3;
  constexpr double SMALL_ARMOR_WIDTH_HALF = 135.0 / 2.0 / 1e3;
  constexpr double BIG_ARMOR_WIDTH_HALF = 229.0 / 2.0 / 1e3;

  const double pitch_diff_range = std::atan2(ARMOR_HEIGHT_HALF, aim_target_distance);
  const double aim_armor_width_half = (armor_size == ArmorSize::SMALL) ? SMALL_ARMOR_WIDTH_HALF : BIG_ARMOR_WIDTH_HALF;
  const double yaw_diff_range = std::atan2(aim_armor_width_half, aim_target_distance);

  if (yaw_diff > yaw_diff_range * shoot_params_.yaw_allow_ratio) return false;
  if (pitch_diff > pitch_diff_range * shoot_params_.pitch_allow_ratio) return false;

  return true;
}

bool FireControlNode::isGimbalOrientationInAllowableRange(
    EulerAngle expect_orientation,
    EulerAngle gimbal_orientation,
    double yaw_range,
    double pitch_range)
{
  const auto [expect_roll, expect_pitch, expect_yaw] = expect_orientation;
  const auto [gimbal_roll, gimbal_pitch, gimbal_yaw] = gimbal_orientation;

  const double yaw_diff = std::abs(expect_yaw - gimbal_yaw);
  const double pitch_diff = std::abs(expect_pitch - gimbal_pitch);
  
  if (yaw_diff > yaw_range) return false;
  if (pitch_diff > pitch_range) return false;

  return true;
}

void FireControlNode::tracked_spinning_unitsCallback(
  const rm_msg::TrackedSpinningUnits::ConstSharedPtr & tracked_units)
{
  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    if (tracked_units->tracked_units.at(unit_id).is_tracked)
    {
      spinning_target_status_.tracked_units.at(unit_id) = tracked_units->tracked_units.at(unit_id);
      get_yaw_queue(spinning_target_status_,unit_id);
    }
  }
}
void FireControlNode::get_yaw_queue(rm_msg::TrackedSpinningUnits spinning_target_status_,int unit_id)
{ 
  
  next_armor_id = -1;
  compare_id = -1;
  select_armor.clear();   
  select_yaw.clear();
  select_pitch.clear();
  armor_r.clear();
  armor_yaw_data.clear();  
  gimbal_yaw_data.clear();
  select_trajectory_armor.clear();
  size_t num_armors = 4;   
  size_t num_samples = 1000;
  armor_yaw_data.reserve(num_armors);
  gimbal_yaw_data.reserve(num_armors);
  select_trajectory_armor.reserve(num_armors);
  select_armor.reserve(num_samples);
  select_yaw.reserve(num_samples);
  select_pitch.reserve(num_samples);
  armor_r.reserve(num_samples);
  for (size_t i = 0; i < num_armors; ++i) {
    std::vector<std::pair<double, double>> inner_vector;
    inner_vector.reserve(num_samples);
    armor_yaw_data.push_back(inner_vector);
    gimbal_yaw_data.push_back(inner_vector);
  }
  SpinResultUnit result;
  const auto trackType = spinning_target_status_.tracked_units.at(unit_id).unit_type;
  result.observe_state = spinning_target_status_.tracked_units.at(unit_id).spinning_state;
  result.observe_stamp = spinning_target_status_.tracked_units.at(unit_id).header.stamp;
  result.now_stamp = this->now();
  const double observe_2_now = (result.now_stamp - result.observe_stamp).seconds();
  result.now_state = updateSpinStatus(result.observe_state, observe_2_now);
  {  // 粗预测
  const double now_2_fire = shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
  const auto fire_state = updateSpinStatus(result.now_state, now_2_fire);
  const double horizontal_center_dist = std::sqrt(
  fire_state.center_x * fire_state.center_x +
  fire_state.center_y * fire_state.center_y);
  bullet_solve_->bulletCompensation(
    horizontal_center_dist,
    fire_state.z1,
    0,
    shoot_params_.bullet_speed,
    result.bullet_flight_time);
  }
  { 

  Eigen::Vector<double, 5> armor[4];
  int armor_cnt = 0;
  const double now_2_hit = shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time + result.bullet_flight_time;
  result.hit_state = updateSpinStatus(result.now_state, now_2_hit);
  const auto getArmor = [&result](double angle, double z, double r, double orgAngle)
  {
  r = std::clamp(r, 0., 1.);
  return Eigen::Vector<double, 5>(
    result.hit_state.center_x - r * std::cos(angle),
    result.hit_state.center_y - r * std::sin(angle),
    z,
    r,
    orgAngle);
   };
  if (
  trackType == "Hero" ||
  trackType == "Engineer" ||
  trackType == "Sentry" ||
  trackType == "ODWInfantry")
  {
  armor_cnt = 4;
  armor[0] = getArmor(result.hit_state.theta,            result.hit_state.z1, result.hit_state.r1, result.now_state.theta);
  armor[1] = getArmor(result.hit_state.theta + M_PI / 2, result.hit_state.z2, result.hit_state.r2, result.now_state.theta + M_PI / 2);
  armor[2] = getArmor(result.hit_state.theta + M_PI,     result.hit_state.z1, result.hit_state.r1, result.now_state.theta + M_PI);
  armor[3] = getArmor(result.hit_state.theta - M_PI / 2, result.hit_state.z2, result.hit_state.r2, result.now_state.theta - M_PI / 2);
  }
  if (trackType == "Outpost")
   {
   armor_cnt = 3;
   armor[0] = getArmor(result.hit_state.theta,                result.hit_state.center_z, result.hit_state.r1, result.now_state.theta);
   armor[1] = getArmor(result.hit_state.theta + M_PI * 2 / 3, result.hit_state.center_z, result.hit_state.r1, result.now_state.theta + M_PI * 2 / 3);
   armor[2] = getArmor(result.hit_state.theta - M_PI * 2 / 3, result.hit_state.center_z, result.hit_state.r1, result.now_state.theta - M_PI * 2 / 3);
   }
   test_time =this->now();
   for (double  i =0.0 ;i< 5.0;i +=0.01)
   {
    int x = i *100;
    rclcpp::Time  each_yaw_time = this->now();
    constexpr int steps_num = 2;
    Eigen::Vector3d aim_position{}; 
    for (int step = 0; step < steps_num; ++step)
     { 
     const double now_2_hit = result.bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
     result.aim_armor_hit_state = updateSpinStatus(result.now_state, now_2_hit);
     }
    result.aim_armor_hit_predict_state = updateSpinStatus(result.aim_armor_hit_state,i);
     for (int armor_id = 0; armor_id < 4; ++armor_id)
     {
     double yaw;
     if( armor_id == 3)
      {
        yaw =result.aim_armor_hit_predict_state.theta - M_PI / 2;
     
      }
     else 
      {
        yaw = result.aim_armor_hit_predict_state.theta + armor_id * M_PI / 2;
      }
     if (yaw >= M_PI) 
      {
      yaw = yaw - 2*M_PI;
      }
    armor_yaw_data[armor_id].emplace_back(x,yaw);
    const auto& s = result.aim_armor_hit_predict_state;
    aim_position.x() = s.center_x - armor[armor_id][3] * cos(yaw);
    aim_position.y() = s.center_y - armor[armor_id][3] * sin(yaw);
    aim_position.z() = armor[armor_id][2];
    const double horizontal_dist = std::sqrt(aim_position.x()*aim_position.x() + aim_position.y()*aim_position.y());
    double pitch = bullet_solve_->bulletCompensation(
    horizontal_dist, aim_position.z(), 0, shoot_params_.bullet_speed, result.bullet_flight_time);
    gimbal_yaw_data[armor_id].emplace_back(x,std::atan2(aim_position.y(), aim_position.x()));
    Eigen::Vector2d tarVec(result.aim_armor_hit_predict_state.center_x, result.aim_armor_hit_predict_state.center_y);
    Eigen::Vector2d armorVec(aim_position.x(), aim_position.y());
    armorVec = tarVec - armorVec;
    tarVec.normalize(), armorVec.normalize();
    const double rltA = acos(tarVec.dot(armorVec));
    if((rltA>= -M_PI/4 ) && (rltA <= M_PI/4))

      {
        if(compare_id != armor_id)
        {
          next_armor_id ++;
          compare_id = armor_id;
        }
      // select_armor.emplace_back(i,std::atan2(aim_position.y(), aim_position.x()));
      select_trajectory_armor.emplace_back(std::array<double, 3>{i, std::atan2(aim_position.y(), aim_position.x()), static_cast<double>(next_armor_id)});
      select_yaw.emplace_back(std::array<double, 3>{i, yaw, static_cast<double>(next_armor_id)});
      select_pitch.emplace_back(std::array<double, 3>{i, pitch, static_cast<double>(next_armor_id)});
      armor_r.emplace_back(x,armor[armor_id][3]);

      }
    
     }
   } 
  }
}
double linearInterpolation(double x0, double y0, double x1, double y1, double x) {
  return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}
double FireControlNode::get_yaw(rclcpp::Time time)
{ 
  auto& data = select_trajectory_armor;
  auto it= std::lower_bound(data.begin(), data.end(), (time-test_time).seconds(),
        [](const std::array<double, 3>& a, double b) {
            return a[0] < b;
        });
  auto right_time = it;
  auto left_time = it -1;
  const auto& left_data = *left_time;   
  const auto& right_data = *right_time; 
  double x0 = left_data[0]; 
  double y0 = left_data[1];  
  double id_0 = left_data[2];
  double x1 = right_data[0]; 
  double y1 = right_data[1]; 
  double id_1 = right_data[2];
  if(id_1 != id_0) return y0;
  else return linearInterpolation(x0,y0,x1,y1,(time-test_time).seconds());
}
double FireControlNode::get_pitch(rclcpp::Time time)
{ 
  auto& data = select_pitch;
  auto it= std::lower_bound(data.begin(), data.end(), (time-test_time).seconds(),
        [](const std::array<double, 3>& a, double b) {
            return a[0] < b;
        });
  auto right_time = it;
  auto left_time = it -1;
  const auto& left_data = *left_time;   
  const auto& right_data = *right_time; 
  double x0 = left_data[0];  
  double y0 = left_data[1];  
  double id_0 = left_data[2];
  double x1 = right_data[0]; 
  double y1 = right_data[1]; 
  double id_1 = right_data[2];
  if(id_1 != id_0) return y0;
  else return linearInterpolation(x0,y0,x1,y1,(time-test_time).seconds());
}
void FireControlNode::tracked_outpost_spinning_unitsCallback(const rm_msg::TrackedSpinningUnits::ConstSharedPtr& outpost_spinning_units)
{
  spinning_target_status_.tracked_units.at(label_2_index.at("Outpost")) = outpost_spinning_units->tracked_units.at(label_2_index.at("Outpost"));
}
void FireControlNode::tracked_linear_unitsCallback(
  const rm_msg::TrackedUnits::ConstSharedPtr & tracked_units)
{
  for(int unit_id = 0; unit_id < 8; ++unit_id)
  {
    const auto &lasts = linear_target_status_.tracked_units.at(unit_id);
    const auto &nows = (*tracked_units).tracked_units.at(unit_id);
    if(lasts.chi_square_count != nows.chi_square_count)
    {
      // Read last
      // RCLCPP_INFO(this->get_logger(), "Size1: %ld", linear_chi_change_time_.at(unit_id).size());
      // if (!linear_chi_change_time_.at(unit_id).empty())
      // {
      //   const auto& last_stamp = *linear_chi_change_time_.at(unit_id).end();
      //   // 剔除异常值
      //   const double min_switch_time = this->get_parameter("min_switch_time").as_double();
      //   if ((nows.header.stamp.nanosec - last_stamp.nanoseconds())*1e-9 < min_switch_time)
      //   {
      //     continue;
      //   }
      // }
      linear_chi_change_time_.at(unit_id).push_back(nows.header.stamp);
    }
  }
  linear_target_status_ = *tracked_units;
}
void FireControlNode::tracked_rune_unitsCallback(const rm_msg::TrackedRune::ConstSharedPtr& rune_units)
{
  rune_target_status_ = *rune_units;
}
void FireControlNode::invincible_stateCallback(const rm_msg::InvincibleState::ConstSharedPtr& invincible_states)
{
    is_invincible = invincible_states->is_invincible;
}
FireControlNode::EulerAngle FireControlNode::Quaterniond2EulerAngle(const Eigen::Quaterniond & q)
{
  // Get armor yaw
  const Eigen::Vector3d face = Eigen::Matrix3d(q).block<3, 1>(0, 0);
  const double yaw = atan2(face.y(), face.x());

  const double h_dist = std::sqrt(face.x() * face.x() + face.y() * face.y());
  const double pitch = atan2(face.z(), h_dist);
  return {0, pitch, yaw};
}

FireControlNode::EulerAngle FireControlNode::getGimbalEulerAngle()
{
  try  // 构造相机坐标系到惯性坐标系的旋转矩阵
  {
    using std::chrono::operator""ms;
    const geometry_msgs::msg::TransformStamped odom2gimbal_transform =
      tf2_buffer_->lookupTransform("odom_frame", "gimbal_frame", tf2::TimePointZero);
    const Eigen::Quaterniond gimbal_quaternion(
      odom2gimbal_transform.transform.rotation.w, odom2gimbal_transform.transform.rotation.x,
      odom2gimbal_transform.transform.rotation.y, odom2gimbal_transform.transform.rotation.z);
    return Quaterniond2EulerAngle(gimbal_quaternion);
  }
  catch (const tf2::TransformException & ex)
  {
    RCLCPP_WARN(this->get_logger(), "Failure: %s.", ex.what());
    return {0.0, -INFINITY, INFINITY};  // for safety
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
    return {0.0, -INFINITY, INFINITY};  // for safety
  }
  return {0.0, -INFINITY, INFINITY};  // for safety
}

double FireControlNode::getGimbalDist(const rm_msg::TrackedUnit & tracked_unit)
{
  geometry_msgs::msg::PoseStamped odom_frame_pose;
  geometry_msgs::msg::PoseStamped gimbal_frame_pose;
  gimbal_frame_pose.header.stamp = tracked_unit.header.stamp;
  gimbal_frame_pose.header.frame_id = "gimbal_frame";
  odom_frame_pose.pose.position.x = tracked_unit.tracked_armor.target_state.x;
  odom_frame_pose.pose.position.y = tracked_unit.tracked_armor.target_state.y;
  odom_frame_pose.pose.position.z = tracked_unit.tracked_armor.target_state.z;
  odom_frame_pose.pose.orientation.w = 1;
  odom_frame_pose.header.stamp = tracked_unit.header.stamp;
  odom_frame_pose.header.frame_id = "odom_frame";
  Eigen::Matrix3d camera2odom_rotation;
  try
  {
    tf2_buffer_->transform(odom_frame_pose, gimbal_frame_pose, "gimbal_frame");
  }
  catch (const tf2::TransformException & ex)
  {
    RCLCPP_WARN(this->get_logger(), "Failure: %s.", ex.what());
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
  }
  const auto & p = gimbal_frame_pose.pose.position;
  const double dist = std::sqrt(p.y * p.y + p.z * p.z);
  return dist;
}
double FireControlNode::getGimbalForwardDist(const rm_msg::TrackedUnit & tracked_unit)
{
  geometry_msgs::msg::PoseStamped odom_frame_pose;
  geometry_msgs::msg::PoseStamped gimbal_frame_pose;
  gimbal_frame_pose.header.stamp = tracked_unit.header.stamp;
  gimbal_frame_pose.header.frame_id = "gimbal_frame";
  odom_frame_pose.pose.position.x = tracked_unit.tracked_armor.target_state.x;
  odom_frame_pose.pose.position.y = tracked_unit.tracked_armor.target_state.y;
  odom_frame_pose.pose.position.z = tracked_unit.tracked_armor.target_state.z;
  odom_frame_pose.pose.orientation.w = 1;
  odom_frame_pose.header.stamp = tracked_unit.header.stamp;
  odom_frame_pose.header.frame_id = "odom_frame";
  Eigen::Matrix3d camera2odom_rotation;
  try
  {
    tf2_buffer_->transform(odom_frame_pose, gimbal_frame_pose, "gimbal_frame");
  }
  catch (const tf2::TransformException & ex)
  {
    RCLCPP_WARN(this->get_logger(), "Failure: %s.", ex.what());
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
  }
  return gimbal_frame_pose.pose.position.x;
}

}  // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::FireControlNode)