#include "fire_control_package/fire_control_node.hpp"
#include <bitset>
namespace rm
{
FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Fire Control Node start...");

  RCLCPP_WARN(this->get_logger(), "ROBOT ID is %s", getEnumValueNameString<ROBOT_TYPE>().c_str());
  last_target_time_ = this->now();
  getyawstart_time =this->now();
  
  declareParams();
  updateParams();
  checkParams();
  
  new_bullet_solve_ = std::make_shared<rm::NewBulletSolve<double, true, false>>(bullet_params);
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

  using namespace std::chrono_literals;
  
  if constexpr (ROBOT_TYPE == RobotType::Sentry)
  {
    sub_invincible_state_ = 
    this->create_subscription<rm_msg::InvincibleState>(
        "/information/invincible_state",
        rclcpp::SensorDataQoS(),
        std::bind(&FireControlNode::invincible_stateCallback,
        this,
        std::placeholders::_1));  
    is_invincible.fill(false);

    sentry_feel_timer_ =
      this->create_wall_timer(100ms, [this](){
        try
        {
          feelGimbalCallback();
        }
        catch(const std::exception& e)
        {
          RCLCPP_ERROR(get_logger(), "feelGimbalCallback() error: %s", e.what());
        };
      });

    sub_left_camera_units_ =
      this->create_subscription<rm_msg::Units>(
          "/left_recognition/autoaim/HIK_Left/units",
          rclcpp::SensorDataQoS(),
          std::bind(&FireControlNode::left_camera_callback,
          this,
          std::placeholders::_1));
    sub_right_camera_units_ =
      this->create_subscription<rm_msg::Units>(
          "/right_recognition/autoaim/HIK_Right/units",
          rclcpp::SensorDataQoS(),
          std::bind(&FireControlNode::right_camera_callback,
          this,
          std::placeholders::_1));
    sub_back_camera_units_ =
      this->create_subscription<rm_msg::Units>(
          "/back_recognition/autoaim/HIK_Back/units",
          rclcpp::SensorDataQoS(),
          std::bind(&FireControlNode::back_camera_callback,
          this,
          std::placeholders::_1));
  }
  
  control_gimbal_timer_ =
    this->create_wall_timer(2ms, std::bind(&FireControlNode::controlGimbalCallback, this));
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
    if(shoot_params_.is_new_or_old)
    {
      const auto target_p = rm::NewBulletSolve<double, true, false>::Point2D{ horizontal_dist, s.z };
      auto calcresult = new_bullet_solve_->calcTheta(target_p);
      if(not calcresult)
      {
        result.aim_pitch = bullet_solve_->bulletCompensation(
          horizontal_dist,
          s.z,
          0,
          shoot_params_.bullet_speed,
          result.bullet_flight_time);
      }
      else
      {
      result.bullet_flight_time = calcresult -> bullet_flight_time.count();
      result.aim_pitch = calcresult -> theta;
      }
    }
    else
    {
    result.aim_pitch = bullet_solve_->bulletCompensation(
      horizontal_dist,
      s.z,
      0,
      shoot_params_.bullet_speed,
      result.bullet_flight_time);
    }
  }
  
  result.hit_stamp =
    result.now_stamp +
    rclcpp::Duration::from_seconds(
      result.bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time);
  result.aim_yaw = std::atan2(result.hit_state.y, result.hit_state.x);

  if (result.hit_state.x != 0 && (result.hit_state.x * result.hit_state.x + result.hit_state.y * result.hit_state.y) != 0) {
    double solving_speed = result.hit_state.x * 
      (-result.hit_state.y / result.hit_state.x * result.hit_state.dx + result.hit_state.dy) / 
      (result.hit_state.x * result.hit_state.x + result.hit_state.y * result.hit_state.y);
    result.speed = solving_speed;
  } 
  else 
  {
    RCLCPP_WARN(this->get_logger(), "Division by zero detected in solving_speed computation. Setting speed to 0.");
    result.speed = 0;
  }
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
    if(shoot_params_.is_new_or_old)
    {
      const auto target_p_ = rm::NewBulletSolve<double, true, false>::Point2D{ horizontal_center_dist, fire_state.z1 };
      auto calcresult_spin = new_bullet_solve_->calcTheta(target_p_);
      if(not calcresult_spin)
      {
        bullet_solve_->bulletCompensation(
        horizontal_center_dist,
        fire_state.z1,
        0,
        shoot_params_.bullet_speed,
        result.bullet_flight_time);
      }
      else
      {
      result.bullet_flight_time = calcresult_spin -> bullet_flight_time.count();
      }
    }
    else
    {
    bullet_solve_->bulletCompensation(
      horizontal_center_dist,
      fire_state.z1,
      0,
      shoot_params_.bullet_speed,
      result.bullet_flight_time);
    }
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

      if((std::abs(result.hit_state.dtheta) >= (shoot_params_.ranged_gimbal_follow_target ? shoot_params_.speed_four_or_two_down: shoot_params_.speed_four_or_two_up) && (std::abs(result.hit_state.dtheta) <  (shoot_params_.gimbal_follow_target ? shoot_params_.spinning_speed_threshold_up : shoot_params_.spinning_speed_threshold_down))))
      {
      shoot_params_.ranged_gimbal_follow_target = true;
      armor_cnt = 2;
      armor[0] = getArmor(result.hit_state.theta,            result.hit_state.z1, result.hit_state.r1, result.now_state.theta);
      armor[1] = getArmor(result.hit_state.theta + M_PI,     result.hit_state.z1, result.hit_state.r1, result.now_state.theta + M_PI);
      }
      else
      {
        shoot_params_.ranged_gimbal_follow_target = false;
        armor_cnt = 4;
        armor[0] = getArmor(result.hit_state.theta,            result.hit_state.z1, result.hit_state.r1, result.now_state.theta);
        armor[1] = getArmor(result.hit_state.theta + M_PI / 2, result.hit_state.z2, result.hit_state.r2, result.now_state.theta + M_PI / 2);
        armor[2] = getArmor(result.hit_state.theta + M_PI,     result.hit_state.z1, result.hit_state.r1, result.now_state.theta + M_PI);
        armor[3] = getArmor(result.hit_state.theta - M_PI / 2, result.hit_state.z2, result.hit_state.r2, result.now_state.theta - M_PI / 2);
      }
      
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
  constexpr int steps_num = 4;
  for (int step = 0; step < steps_num; ++step)
  {
    const double now_2_hit = result.bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
    result.aim_armor_hit_state = updateSpinStatus(result.aim_armor_now_state, now_2_hit);

    const auto& s = result.aim_armor_hit_state;
    aim_position.x() = s.center_x - s.r1 * cos(s.theta);
    aim_position.y() = s.center_y - s.r1 * sin(s.theta);
    aim_position.z() = s.z1;

    const double horizontal_dist = std::sqrt(aim_position.x()*aim_position.x() + aim_position.y()*aim_position.y());
    if(shoot_params_.is_new_or_old)
    {
      const auto target_p_1 = rm::NewBulletSolve<double, true, false>::Point2D{ horizontal_dist, aim_position.z() };
      auto calcresult_spin_1 = new_bullet_solve_ -> calcTheta(target_p_1);
      if(not calcresult_spin_1)
      {
        result.aim_pitch = bullet_solve_->bulletCompensation(
          horizontal_dist, aim_position.z(), s.center_dz, shoot_params_.bullet_speed, result.bullet_flight_time);
      }
      else
      {
        result.aim_pitch = calcresult_spin_1 -> theta;
      }
    }
    else
    {
      result.aim_pitch = bullet_solve_->bulletCompensation(
        horizontal_dist, aim_position.z(), s.center_dz, shoot_params_.bullet_speed, result.bullet_flight_time);
    }
  }
  // debug
  {
    debug_msg_.aim_x = aim_position.x();
    debug_msg_.aim_y = aim_position.y();
    debug_msg_.aim_z = aim_position.z();
    debug_msg_.aim_yaw = result.aim_armor_hit_state.theta;
  }


  const auto& s = result.aim_armor_hit_state;
  double x = aim_position.x();
  double y = aim_position.y();
  double denominator = x * x + y * y;

  if (std::abs(x) > 1e-6 && std::abs(denominator) > 1e-6) 
  {
    double solving_speed = x * (
      ( - y / x * (result.aim_armor_hit_state.center_dx + s.r1 * std::sin(s.theta) * result.aim_armor_hit_state.dtheta) )
      + (result.aim_armor_hit_state.center_dy - s.r1 * std::cos(s.theta) * result.aim_armor_hit_state.dtheta)
    ) / denominator;
    result.speed = solving_speed;
  } 
  else 
  {
    RCLCPP_WARN(this->get_logger(), "Division by zero detected in solving_speed computation. Setting speed to 0.");
    result.speed = 0;
  }
  
  if(std::abs(result.aim_armor_hit_state.dtheta) <= (shoot_params_.gimbal_follow_target ? shoot_params_.spinning_speed_threshold_up : shoot_params_.spinning_speed_threshold_down) )
  { 
    getGimbalYaw(aim_position, result);
  }
  else 
  {
    result.aim_yaw = std::atan2(aim_position.y(), aim_position.x());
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
  return result;
}
FireControlNode::RuneResultUnit FireControlNode::computeRuneAim()
{
  // RCLCPP_INFO(this->get_logger(), "shit1");
  // RCLCPP_INFO(this->get_logger(), "bullet params : %lf,%lf,%lf,%lf,%lf,%lf", bullet_params.bullet_v, bullet_params.bullet_m, bullet_params.bullet_r, bullet_params.rho, bullet_params.g, bullet_params.mu);
  // Protect
  if (!rune_target_status_.is_tracked) return RuneResultUnit();
  
  RuneResultUnit result;//ZI

  result.hit_state = rune_target_status_.target_state;
  result.observe_stamp = rune_target_status_.header.stamp;
  result.rune_type = autoaim_mode_;

  result.aim_yaw = std::atan2(result.hit_state.y, result.hit_state.x);

  
  const auto& s = result.hit_state;
  const double horizontal_dist = std::sqrt(s.x*s.x + s.y*s.y);
  {
    debug_msg_.rune_distance = horizontal_dist;
  }
  RCLCPP_INFO(this->get_logger(), "%lf, %lf", horizontal_dist, s.z);
  const auto target_p_rune = NewBulletSolve::Point2D{horizontal_dist, s.z};
  const auto calcresult_rune = new_bullet_solve_->calcTheta(target_p_rune);
  if (!calcresult_rune) {
    RCLCPP_INFO(this->get_logger(), "calc err");
  }
  result.aim_pitch = calcresult_rune->theta;
  result.is_ok = true;

  // RCLCPP_INFO(this->get_logger(), "shit3");
  return result;
}

void FireControlNode::controlGimbalCallback()
{
  // Publish Debug
  {
    pub_debug_msg_->publish(debug_msg_);
    has_target_this_frame_ = false;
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
    rune_target_status_.is_tracked =false;

    const auto linear_target = computeLinearAim();
    auto spinning_target = computeSpinningAim();
    // 判断使用的Tracker模型
    switch(chooseTrackerModel(linear_target, spinning_target))
    { 
      case TrackerModelType::EMPTY:
        return;
      
      // 根据使用的Tracker模型进行火控
      case TrackerModelType::CV_MODEL:
        this->updateTargetFromCVModel(linear_target, now_gimbal_orientation, target_gimbal_orientation, send_packet, fire_command);
        break;
      case TrackerModelType::SPINNING_MODEL:
        this->updateTargetFromSpinningModel(spinning_target, now_gimbal_orientation, target_gimbal_orientation, send_packet, fire_command);
        break;
      default:
        if(model_type != TrackerModelType::CV_MODEL && model_type != TrackerModelType::SPINNING_MODEL)
        {
          RCLCPP_ERROR(this->get_logger(), "Unknown Model Type");
        }
        return;
    }
  }
  else if (autoaim_mode_ == "small" || autoaim_mode_ == "big")
  {
    // 打符手动开火
    fire_command = FireCommand::CEASE_FIRE;
    // send_packet.yaw_speed = 0.0;

    const double rune_yaw_offset = 0;
    const double rune_pitch_offset = 0;

    const double rune_dt = (this->now() - rune_target_status_.header.stamp).seconds();

    if (rune_target_status_.is_tracked && rune_dt <= 0.3)
    {
      const auto rune_target = computeRuneAim();

      if (rune_target.is_ok)
      {
        target_gimbal_orientation.yaw =
          rune_target.aim_yaw + deg2rad(rune_yaw_offset);
        target_gimbal_orientation.pitch =
          rune_target.aim_pitch + deg2rad(rune_pitch_offset);
      }
      else
      {
        RCLCPP_WARN(this->get_logger(), "Rune aim computation failed.");
      }
    }
    else
    {
      // 回中
      send_packet.yaw= 0.0f;
      send_packet.pitch = 0.0f;

      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "Rune lost, returning to center. dt=%.3f", rune_dt);
    }

    target_gimbal_orientation.yaw   += deg2rad(shoot_params_.yaw_offset);
    target_gimbal_orientation.pitch += deg2rad(shoot_params_.pitch_offset);
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown Autoaim Mode");
    return;
  }
  if (!has_target_this_frame_ && enable_lost_target_recenter_)
  {
    const double lost_time = (this->now() - last_target_time_).seconds();
    if (lost_time > lost_target_recenter_time_)
    {
      target_gimbal_orientation.yaw = recenter_yaw_;
      target_gimbal_orientation.pitch = recenter_pitch_;
      fire_command = FireCommand::CEASE_FIRE;
      send_packet.yaw_speed = 0.0f;

      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "Target lost, gimbal recentering.");
    }
  }
  
  {  // debug
    debug_msg_.expect_yaw = rad2deg(target_gimbal_orientation.yaw);
    debug_msg_.expect_pitch = rad2deg(target_gimbal_orientation.pitch);
    debug_msg_.tracker_model_type = static_cast<double>(model_type);
  }

  if (
    !std::isfinite(target_gimbal_orientation.yaw) ||
    !std::isfinite(target_gimbal_orientation.pitch))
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
  if constexpr (ROBOT_TYPE == RobotType::Sentry)
  {
    if(is_invincible[(id_lock_ < 5) ? id_lock_ : (id_lock_-1)])
        fire_command = FireCommand::CEASE_FIRE;
  }
  send_packet.allow_shoot = (fire_command == FireCommand::OPEN_FIRE) ? 1U : 0U;

  debug_msg_.allow_shoot = send_packet.allow_shoot;
  
  send_packet.yaw = static_cast<float>(target_gimbal_orientation.yaw);
  send_packet.pitch = static_cast<float>(target_gimbal_orientation.pitch);
  send_packet.health_check = 1U;
  send_packet.target_state = (model_type == TrackerModelType::CV_MODEL) ? 1U : 2U;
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

void FireControlNode::feelGimbalCallback()
{
  // Remove
  if ((now() - left_camera_units_.header.stamp).seconds() > 1.0)
  {
    left_camera_units_ = autoaim_sys_interfaces::msg::Units{};
  }
  if ((now() - right_camera_units_.header.stamp).seconds() > 1.0)
  {
    right_camera_units_ = autoaim_sys_interfaces::msg::Units{};
  }
  if ((now() - back_camera_units_.header.stamp).seconds() > 1.0)
  {
    back_camera_units_ = autoaim_sys_interfaces::msg::Units{};
  }

  if (id_lock_ != -1) return;

  double yaw_offset = 0;
  autoaim_sys_interfaces::msg::Units units;
  bool is_has_hero = false;

  auto is_units_empty = [&](const autoaim_sys_interfaces::msg::Units& units)->bool{
    bool is_empty = true;
    for (const auto& unit : units.units) {
      if (unit.armors.empty()) continue;
      if ("Outpost" == unit.unit_type) continue;

      is_empty = false;
      break;
    }
    return is_empty;
  };

  auto is_units_has_hero = [&](const autoaim_sys_interfaces::msg::Units& units)->bool{
    return !units.units.at(0).armors.empty();
  };

  auto clear_send = [&](){
    DownloadCMD_2 send_packet{};
    send_packet.is_find_target = 0u;
    send_packet.is_hero = 0u;
    send_packet.big_yaw_target_offset = 0.f;

    drivers_interfaces::msg::SerialData serial_data;
    serial_data.cmd = 2;
    serial_data.data.resize(sizeof(send_packet));
    std::copy(
      reinterpret_cast<uint8_t *>(&send_packet),
      reinterpret_cast<uint8_t *>(&send_packet) + sizeof(send_packet), serial_data.data.begin());
    send_serial_data_->publish(serial_data);
  };

  if (is_units_has_hero(left_camera_units_))
  {
    is_has_hero = true;
    units = left_camera_units_;
  }
  else if (is_units_has_hero(right_camera_units_))
  {
    is_has_hero = true;
    units = right_camera_units_;
  }
  else if (is_units_has_hero(back_camera_units_))
  {
    is_has_hero = true;
    units = back_camera_units_;
  }

  if (!is_has_hero)
  {
    if (!is_units_empty(left_camera_units_))
    {
      units = left_camera_units_;
      yaw_offset = M_PI / 2.0;
      // RCLCPP_INFO(get_logger(), "left");
    }
    else if (!is_units_empty(right_camera_units_))
    {
      units = right_camera_units_;
      yaw_offset = -M_PI / 2.0;
      // RCLCPP_INFO(get_logger(), "right");
    }
    else if (!is_units_empty(back_camera_units_))
    {
      units = back_camera_units_;
      yaw_offset = M_PI;
      // RCLCPP_INFO(get_logger(), "back");
    }
    else
    {
      clear_send();
      return;
    }
  }

  for (size_t id = 0; id < 8; ++id)
  {
    const auto unit = units.units.at(id);

    if (unit.armors.empty()) continue;
    if (unit.armors.at(0).pose.position.x > 5) continue;

    const auto& armor = unit.armors.at(0);
    id_lock_ = id;
    DownloadCMD_2 send_packet{};
    send_packet.is_find_target = 1u;
    send_packet.is_hero = is_has_hero;
    const double std_control_big_yaw = std_rad(yaw_offset + std::atan2(armor.pose.position.y, armor.pose.position.x));
    send_packet.big_yaw_target_offset = static_cast<float>(std_control_big_yaw);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Sentry Feel Unit id: %ld", id);

    drivers_interfaces::msg::SerialData serial_data;
    serial_data.cmd = 2;
    serial_data.data.resize(sizeof(send_packet));
    std::copy(
      reinterpret_cast<uint8_t *>(&send_packet),
      reinterpret_cast<uint8_t *>(&send_packet) + sizeof(send_packet), serial_data.data.begin());
    send_serial_data_->publish(serial_data);
    return;
  }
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
  try
  {
    id_lock_ = getLockIdFunctionMap_.at(ROBOT_TYPE)(id_lock_, now_stamp, linear_state, spinning_state);
  }
  catch(const std::out_of_range& e)
  {
    getLockIdForInfantry(id_lock_, now_stamp, linear_state, spinning_state);
    RCLCPP_ERROR(this->get_logger(), "%s getLockId Handler is empty(%s), use Infantry", getEnumValueNameString<ROBOT_TYPE>().c_str(), e.what());
  }
}

FireControlNode::EulerAngle FireControlNode::getAllowableRange(
  double aim_target_distance,
  ArmorSize armor_size)
{
  constexpr double ARMOR_HEIGHT_HALF = 125.0 / 2.0 / 1e3;
  constexpr double SMALL_ARMOR_WIDTH_HALF = 135.0 / 2.0 / 1e3;
  constexpr double BIG_ARMOR_WIDTH_HALF = 229.0 / 2.0 / 1e3;
  const double pitch_diff_range = std::atan2(ARMOR_HEIGHT_HALF, aim_target_distance);
  const double aim_armor_width_half = (armor_size == ArmorSize::SMALL) ? SMALL_ARMOR_WIDTH_HALF : BIG_ARMOR_WIDTH_HALF;
  const double yaw_diff_range = std::atan2(aim_armor_width_half, aim_target_distance);
  return {0.0, pitch_diff_range, yaw_diff_range};
}

bool FireControlNode::isGimbalOrientationInAllowableRange(
  double aim_target_distance,
  EulerAngle expect_orientation,
  EulerAngle gimbal_orientation,
  ArmorSize armor_size)
{
  const auto& range = getAllowableRange(aim_target_distance, armor_size);

  return isGimbalOrientationInAllowableRange(
    expect_orientation,
    gimbal_orientation,
    range);
}

bool FireControlNode::isGimbalOrientationInAllowableRange(
    EulerAngle expect_orientation,
    EulerAngle gimbal_orientation,
    EulerAngle angle_range)
{
  const auto [expect_roll, expect_pitch, expect_yaw] = expect_orientation;
  const auto [gimbal_roll, gimbal_pitch, gimbal_yaw] = gimbal_orientation;

  const double yaw_diff = std::abs(expect_yaw - gimbal_yaw);
  const double pitch_diff = std::abs(expect_pitch - gimbal_pitch);
  
  if (yaw_diff > angle_range.yaw) return false;
  if (pitch_diff > angle_range.pitch) return false;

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
    }
  }
  
  if (shoot_params_.is_trajectory)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Trajectory Planning had error, please stop use");
    try
    {
      load_spin_units(tracked_units);
    }
    catch(const std::exception& e)
    {
      RCLCPP_ERROR(get_logger(), "TP Load Spin Units Error: %s", e.what());
    }
  }
}

void FireControlNode::load_spin_units(const rm_msg::TrackedSpinningUnits::ConstSharedPtr & tracked_units)
{
  size_t num_armors = 10;   
  size_t num_samples = 1000;

  if (ready_tr_yaw.size() == 0)
  {
    for (size_t i = 0; i < num_armors; ++i) 
    {
      std::vector<GimbalInformation> inner_vector;
      inner_vector.reserve(num_samples);
      select_pitch.push_back(inner_vector);
      all_yaw.push_back(inner_vector);
      ready_tr_yaw.push_back(inner_vector);
    }
  }

  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    if (tracked_units->tracked_units.at(unit_id).is_tracked)
    {
      spinning_target_status_.tracked_units.at(unit_id) = tracked_units->tracked_units.at(unit_id);
      all_yaw.at(unit_id).clear();
      select_pitch.at(unit_id).clear();
      select_pitch.at(unit_id).reserve(num_samples);
      all_yaw.at(unit_id).reserve(num_samples);
      const int recentLinearChange = linear_chi_change_time_.at(unit_id).size();
      bool isCVModel = (model_type == TrackerModelType::CV_MODEL);
      if (
        recentLinearChange >= (isCVModel? shoot_params_.change_threshold_up :shoot_params_.change_threshold_down) &&
        std::abs(spinning_target_status_.tracked_units.at(unit_id).spinning_state.dtheta) >= (isCVModel ? shoot_params_.speed_threshold_up : shoot_params_.speed_threshold_down))
      {
        get_yaw_queue(unit_id);
      }
    }
  }
}

void FireControlNode::get_yaw_queue(int unit_id)
{ 
  std::vector<std::pair<rclcpp::Time, rclcpp::Time>> tr_time_que; //轨迹规划中用来拼接时间用
  std::vector<GimbalInformation> Storage_splicing_yaw ;  //用来轨迹规划拼接用的yaw
  std::vector<GimbalInformation> trajectory_armor;     //进行角度限制后的yaw轴角度
  std::vector<GimbalInformation> select_trajectory_armor;   //云台yaw的数据
  next_armor_id = -1;
  compare_id = -1; 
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
  getyawstart_time =spinning_target_status_.tracked_units.at(unit_id).header.stamp;
  rclcpp::Time each_yaw_time = spinning_target_status_.tracked_units.at(unit_id).header.stamp;  
  rclcpp::Time compare_time =spinning_target_status_.tracked_units.at(unit_id).header.stamp;
  constexpr int steps_num = 2;
  Eigen::Vector3d aim_position{}; 
  for (int step = 0; step < steps_num; ++step)
  { 
   const double now_2_hit = result.bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
   result.aim_armor_hit_state = updateSpinStatus(result.now_state, now_2_hit);
  }
  for (double  i =0.0 ;i< 1.0;i +=0.002)
  {
   result.aim_hit_predict_state = updateSpinStatus(result.aim_armor_hit_state,i);
   for (int armor_id = 0; armor_id < 4; ++armor_id)
   {
    double yaw;
    if(armor_id == 3)
    {
      yaw =result.aim_hit_predict_state.theta - M_PI / 2;
    }
    else 
    {
      yaw = result.aim_hit_predict_state.theta + armor_id * M_PI / 2;
    }
    if (yaw >= M_PI) 
    {
    yaw = yaw - 2*M_PI;
    }
    const auto& s = result.aim_hit_predict_state;
    aim_position.x() = s.center_x - armor[armor_id][3] * cos(yaw);
    aim_position.y() = s.center_y - armor[armor_id][3] * sin(yaw);
    aim_position.z() = armor[armor_id][2];
    const double horizontal_dist = std::sqrt(aim_position.x()*aim_position.x() + aim_position.y()*aim_position.y());
    double pitch;
      pitch = bullet_solve_->bulletCompensation(
        horizontal_dist, aim_position.z(), 0, shoot_params_.bullet_speed, result.bullet_flight_time);
    Eigen::Vector2d tarVec(result.aim_hit_predict_state.center_x, result.aim_hit_predict_state.center_y);
    Eigen::Vector2d armorVec(aim_position.x(), aim_position.y());
    armorVec = tarVec - armorVec;
    tarVec.normalize(), armorVec.normalize();
    const double rltA = acos(tarVec.dot(armorVec));
    //第一次限制
    if((rltA>= -M_PI/4 ) && (rltA <= M_PI/4))
    {
     double solving_speed = (-( aim_position.y() * (armor[armor_id][3] * sin(yaw)))-(aim_position.x() * (armor[armor_id][3] * cos(yaw)))) * result.aim_hit_predict_state.dtheta /((aim_position.x() * aim_position.x()) + (aim_position.y() * aim_position.y()));
     if(compare_id != armor_id)
     {
      next_armor_id ++;    //计算下一个装甲板的id
      compare_id = armor_id;
     }
     select_trajectory_armor.emplace_back(each_yaw_time,solving_speed, std::atan2(aim_position.y(), aim_position.x()),0.0,next_armor_id);
     select_pitch[unit_id].emplace_back(each_yaw_time,solving_speed,pitch,0.0,next_armor_id);
     if((rltA>= -M_PI/6 ) && (rltA <= M_PI/6)) //第二次限制用来储存轨迹规划所用的yaw
     {  
     trajectory_armor.emplace_back(each_yaw_time,solving_speed, std::atan2(aim_position.y(), aim_position.x()), 0.0,next_armor_id);
     }
    }
   }
    rclcpp::Duration duration(std::chrono::milliseconds(2));//每次增加2ms用来之后的更新调用
    each_yaw_time = each_yaw_time + duration;
  } 
 
 if(trajectory_armor.empty())
 {
   RCLCPP_ERROR(this->get_logger(), "trajectory_armor error");
   return ;
 }
 //如果ready_tr_yaw不为空就可以进行判断是跟随状态还是轨迹规划状态
  if(ready_tr_yaw[unit_id].size() != 0)
  {
  //在上一次的代码中找到当前时间对应的信息
  auto it_select = std::find_if(
    ready_tr_yaw[unit_id].begin(), 
    ready_tr_yaw[unit_id].end(), 
    [this](const auto& entry) {
        return entry.yaw_stamp.seconds() >= this->getyawstart_time.seconds();}); 
    //保护性处理防止崩溃
    //入如果当前是在轨迹规划处理的状态
    if((it_select)->next_armor_id  == -1)
    {
      if (it_select == ready_tr_yaw[unit_id].begin()) {
        RCLCPP_ERROR(this->get_logger(), "Invalid iterator ");
        return ; // 返回一个默认值
      }    
    //在当前时间轴下找到轨迹规划开始的时间
    auto it_start_first = std::find_if(
      ready_tr_yaw[unit_id].begin(), 
      ready_tr_yaw[unit_id].end(), 
      [&select_trajectory_armor](const auto& entry) {
          return entry.yaw_stamp.seconds()> select_trajectory_armor[0].yaw_stamp.seconds();});
       
    //找到轨迹规划结束的时间
    auto it_end_first = std::find_if(
      it_start_first, 
      ready_tr_yaw[unit_id].end(), 
      [this](const auto& entry) {
        return entry.yaw_stamp.seconds() >= this->compare_trtime;});
    //用来擦除trajectory_armor中与需要规划的轨迹重复的部分
    auto it_delete = std::find_if(
        trajectory_armor.begin(), 
        trajectory_armor.end(),
        [&it_end_first](const auto& entry) {
          return entry.yaw_stamp.seconds() >= it_end_first ->yaw_stamp.seconds();});
       
    size_t position_t = std::distance(trajectory_armor.begin(),  it_delete );//计算需要擦除的位置
    if(position_t >2)  //防止误计算不需要擦除的位置也可能是1
     {
      trajectory_armor.erase(trajectory_armor.begin(), it_delete);
      it_delete = std::find_if(
        trajectory_armor.begin(), 
        trajectory_armor.end(),
        [&it_end_first ](const auto& entry) {
          return entry.yaw_stamp.seconds() >= it_end_first ->yaw_stamp.seconds();});
     }
    //实时轨迹规划
    if(it_start_first == ready_tr_yaw[unit_id].begin())
    {
     RCLCPP_INFO(this->get_logger(), "Invalid  get_yaw");
     return ; // 返回一个默认值
    }

     TP instance(500);
     state(0) = (it_start_first-1)->yaw;
     state(1) = (it_end_first-1)->yaw;
     state(2) = (it_start_first-1)->yaw_rate;
     state(3) = (it_end_first-1)->yaw_rate;
     state(4) = (it_start_first-1)->yaw_accel;
     state(5) = 0.0;
     double first_trajectory_time = (it_end_first-1)->yaw_stamp.seconds()-(it_start_first-1)->yaw_stamp.seconds();
     instance.PlanTrajectory(state,first_trajectory_time);
     instance.MaxAccel();
     double max_yaw_accel = instance.GetMaxAccel();
    //更新轨迹规划计算出来的新曲线，储存到一个新的vector中用来拼接轨迹
    for (auto current_it = it_start_first-1; current_it < it_end_first; ++current_it) 
     {
      double yaw = instance.Update(current_it->yaw_stamp.seconds()-(it_start_first-1)->yaw_stamp.seconds());
      double accel = instance.GetAcceleration(current_it->yaw_stamp.seconds()-(it_start_first-1)->yaw_stamp.seconds());
      if(std::abs(max_yaw_accel) >= 20.0)
       {
         Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,current_it->yaw_rate,current_it->yaw,current_it->yaw_accel,-1);
       }
       else
       {
       Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,current_it->yaw_rate,yaw,accel,-1);
       }
     }
     
    //从拼接后的轨迹来进行计算下面两个else逻辑与此逻辑相同，仅在此段进行注释
    size_t position = std::distance(trajectory_armor.begin(), it_delete);  //计算位置
    rclcpp::Duration duration(std::chrono::milliseconds(2));   //减少2ms用来确保第一次的compare_time永远小于时间
    compare_time = compare_time - duration;
    for(size_t i=position;i<trajectory_armor.size()-1;i++)
     {
      if(position >=trajectory_armor.size()) break;
      const auto & data = trajectory_armor[i];
      const auto & data_next = trajectory_armor[i+1];
      if(trajectory_armor[i].yaw_stamp.seconds() <= compare_time.seconds()) //如果已经在轨迹规划的时间段则不继续进行规划
      {
        continue;
      }
      if(data.next_armor_id != data_next.next_armor_id)  //如果在trajectory_armor中id发生变化则意味着装甲板发生切换
      {
        TP instance(500);
        state(0) = trajectory_armor[i].yaw;
        state(1) = trajectory_armor[i+1].yaw;
        state(2) = trajectory_armor[i].yaw_rate;
        state(3) = trajectory_armor[i+1].yaw_rate;
        state(4) = 0.0;
        state(5) = 0.0;
        double t;
        for(size_t s= i+1;s<trajectory_armor.size()-1;s++) //计算即将被击打的装甲板的时间是否足够允许被击打
        { 
          if(s>=trajectory_armor.size()-1) break;
          if(trajectory_armor[s].next_armor_id !=trajectory_armor[s+1].next_armor_id )
          {
            t =(trajectory_armor[s].yaw_stamp.seconds()- trajectory_armor[i+1].yaw_stamp.seconds());
            break;
          }
        }
        double trajectory_time;
        trajectory_time = trajectory_armor[i+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
        instance.PlanTrajectory(state,trajectory_time);
        instance.MaxAccel();
        double max_accel = instance.GetMaxAccel();
        if ((max_accel <= 70.0) &&(t >=shoot_params_.stop_fire_time)) //打击四块装甲板，将他们的时间储存起来
        { 
          compare_time = trajectory_armor[i+2].yaw_stamp;
          tr_time_que.emplace_back(data.yaw_stamp,data_next.yaw_stamp);
        }
        else //打击两块装甲板或者更少的情况，计算逻辑与上面一样
        { 

          for(size_t j= i+1;j<trajectory_armor.size()-2;j++)
          { 
            if(j >=trajectory_armor.size()-3) break;
            if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
            { 
        
              state(1) = trajectory_armor[j+1].yaw;  //更新选定的目标的角速度和角度
              state(3) = trajectory_armor[j+1].yaw_rate;
              double t_predict;
              for(size_t k= j+1;k<trajectory_armor.size()-1;k++)
              { 
                if(k >=trajectory_armor.size()-2) break;
                if(trajectory_armor[k].next_armor_id !=trajectory_armor[k+1].next_armor_id )
                {
                  t_predict =trajectory_armor[k].yaw_stamp.seconds() - trajectory_armor[j+1].yaw_stamp.seconds();
                  break;
                }
              }
              double trajectory_time_double = trajectory_armor[j+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
              instance.PlanTrajectory(state,trajectory_time_double );
              instance.MaxAccel();
              double max_accel_double = instance.GetMaxAccel();
              if ((max_accel_double <= 70.0) &&(t_predict >=shoot_params_.stop_fire_time))
              { 
                compare_time = trajectory_armor[j+2].yaw_stamp;   
                //轨迹规划的截至时间用来确保后续一定不会进入轨迹规划
                tr_time_que.emplace_back(data.yaw_stamp,trajectory_armor[j+1].yaw_stamp);
                break;
              }
            }
          }
        }
      }
     }
     //第二步，利用找到的时间进行轨迹的拼接
     for (const auto& tr_time_pair : tr_time_que) 
     {
      //找到轨迹规划开始的时间
      auto start_it_second = std::find_if(
            select_trajectory_armor.begin(), 
            select_trajectory_armor.end(), 
            [&tr_time_pair](const auto& entry) {
                return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.first.seconds())<1e-6);});
      //找到轨迹规划结束的时间
      auto end_it_second = std::find_if(
            start_it_second, 
            select_trajectory_armor.end(), 
            [&tr_time_pair](const decltype(select_trajectory_armor)::value_type& entry) {
                return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.second.seconds())<1e-6);});
      //利用轨迹规划的时间找到轨迹
      TP instance(500);
      state(0) = start_it_second->yaw;
      state(1) = end_it_second->yaw;
      state(2) = start_it_second->yaw_rate;
      state(3) = end_it_second->yaw_rate;
      state(4) = 0.0;
      state(5) = 0.0;
      double trajectory_time = end_it_second->yaw_stamp.seconds() - start_it_second->yaw_stamp.seconds();
      instance.PlanTrajectory(state,trajectory_time);
      for (auto current_it = start_it_second+1; current_it < end_it_second; ++current_it) 
        {
        double yaw =instance.Update(current_it->yaw_stamp.seconds()-start_it_second->yaw_stamp.seconds());
        double rate = instance.GetVelocity(current_it->yaw_stamp.seconds()-start_it_second->yaw_stamp.seconds());
        double accel = instance.GetAcceleration(current_it->yaw_stamp.seconds()-start_it_second->yaw_stamp.seconds());
        auto it_find_repeat = std::find_if(
          trajectory_armor.begin(), 
          trajectory_armor.end(), 
          [&current_it](const GimbalInformation& entry) {
              return (std::abs(entry.yaw_stamp.seconds() - current_it->yaw_stamp.seconds())) < 1e-6;
          }
      );
      //对轨迹规划中替换与trajectory_armor中重复的部分进行替换
      if((it_find_repeat != trajectory_armor.end())&&( current_it != start_it_second))
        { 
          it_find_repeat->yaw_stamp =current_it->yaw_stamp;
          it_find_repeat-> yaw_rate=rate;
          it_find_repeat->yaw =yaw;
          it_find_repeat->yaw_accel =accel;
          it_find_repeat->next_armor_id =-1;
        }
        else
        {
        Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,rate,yaw,accel,-1);
        }
       }
     } 
     //第三步进行轨迹拼接
     std::merge(
      trajectory_armor.begin(), trajectory_armor.end(),
      Storage_splicing_yaw.begin(), Storage_splicing_yaw.end(),
      std::back_inserter(all_yaw[unit_id]),
      [](const GimbalInformation& a, const GimbalInformation& b) {
          return a.yaw_stamp < b.yaw_stamp;});
      //找到当前时刻的轨迹时间
      for (const auto& each_all_yaw :all_yaw[unit_id]) 
      {
        if((each_all_yaw.yaw_stamp.seconds() >=compare_trtime) && (each_all_yaw.next_armor_id != -1))
        {
          compare_trtime = each_all_yaw.yaw_stamp.seconds();
          break;
        }
      }
    }
    else //轨迹规划中跟踪的时间
     {
      rclcpp::Duration duration(std::chrono::milliseconds(2));
      compare_time = compare_time - duration;
      for(size_t i=0;i<trajectory_armor.size()-1;i++)
      { 
      if(trajectory_armor[i].yaw_stamp.seconds() <= compare_time.seconds())
        {
          continue;
        }
      if(trajectory_armor[i].next_armor_id != trajectory_armor[i+1].next_armor_id)
        {
          TP instance(500);
          state(0) = trajectory_armor[i].yaw;
          state(1) = trajectory_armor[i+1].yaw;                                           
          state(2) = trajectory_armor[i].yaw_rate;
          state(3) = trajectory_armor[i+1].yaw_rate;
          state(4) = 0.0;
          state(5) = 0.0;
          double t;
          for(size_t j= i+1;j<trajectory_armor.size()-1;j++)
          {
            if(j >=trajectory_armor.size()-1) break;
          if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
            {
              t =(trajectory_armor[j].yaw_stamp - trajectory_armor[i+1].yaw_stamp).seconds();
              break;
            }
          }
          double trajectory_time;
          trajectory_time = trajectory_armor[i+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
          instance.PlanTrajectory(state,trajectory_time);
          instance.MaxAccel();
          double max_accel = instance.GetMaxAccel();
          if ((max_accel <= 70.0) &&(t >=shoot_params_.stop_fire_time))
          {
            compare_time = trajectory_armor[i+2].yaw_stamp;
            tr_time_que.emplace_back(trajectory_armor[i].yaw_stamp,trajectory_armor[i+1].yaw_stamp);
          }
          else
          {
            for(size_t j= i+1;j<trajectory_armor.size()-2;j++)
            {
              if(j >=trajectory_armor.size()-2) break;
              if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
              {
              state(1) = trajectory_armor[j+1].yaw;
              state(3) = trajectory_armor[j+1].yaw_rate;
              double t_predict;
              for(size_t k= j+1;k<trajectory_armor.size()-1;k++) 
              {
                if(k >=trajectory_armor.size()-1) break;
                if(trajectory_armor[k].next_armor_id !=trajectory_armor[k+1].next_armor_id )
                {
                t_predict =trajectory_armor[k].yaw_stamp.seconds() - trajectory_armor[j+1].yaw_stamp.seconds();
                break;
                }
              }
              double trajectory_time_double = trajectory_armor[j+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
              instance.PlanTrajectory(state,trajectory_time_double );
              instance.MaxAccel();
              double max_accel_double = instance.GetMaxAccel();
              if ((max_accel_double <= 70.0) &&(t_predict >=shoot_params_.stop_fire_time))
              { 
              compare_time = trajectory_armor[j+2].yaw_stamp; 
              tr_time_que.emplace_back(trajectory_armor[i].yaw_stamp,trajectory_armor[j+1].yaw_stamp);
              break;
              }
              }
            }
          }
        }
      }
   // 第二步找到轨迹
      for (const auto& tr_time_pair : tr_time_que) 
      {
        auto start_it = std::find_if(
              select_trajectory_armor.begin(), 
              select_trajectory_armor.end(), 
              [&tr_time_pair](const auto& entry) {
                  return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.first.seconds())<1e-6);
              }
          );
        auto end_it = std::find_if(
              start_it, 
              select_trajectory_armor.end(), 
              [&tr_time_pair](const auto& entry) {
                  return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.second.seconds())<1e-6);
              }
          );
        TP instance(500);
        state(0) = start_it->yaw;
        state(1) = end_it->yaw;
        state(2) = start_it->yaw_rate;
        state(3) = end_it->yaw_rate;
        state(4) = 0.0;
        state(5) = 0.0;
        double trajectory_time = end_it->yaw_stamp.seconds() - start_it->yaw_stamp.seconds();
        instance.PlanTrajectory(state,trajectory_time);
        instance.MaxAccel();
        for (auto current_it = start_it+1; current_it < end_it; ++current_it) 
        {
          double yaw =instance.Update(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
          double rate = instance.GetVelocity(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
          double accel = instance.GetAcceleration(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
          auto it_find_repeat = std::find_if(
            trajectory_armor.begin(), 
            trajectory_armor.end(), 
            [&current_it](const GimbalInformation& entry) {
                return (std::abs(entry.yaw_stamp.seconds() - current_it->yaw_stamp.seconds())) < 1e-6;
            }
        );
          if((it_find_repeat != trajectory_armor.end())&&( current_it != start_it))
          { 
            it_find_repeat-> yaw_rate=rate;
            it_find_repeat->yaw =yaw;
            it_find_repeat->yaw_accel =accel;
            it_find_repeat->next_armor_id =-1;
          }
          else
          {
          Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,rate,yaw,accel,-1);
          }
        }
      }
       //   第三步拼接
      std::merge(
           trajectory_armor.begin(), trajectory_armor.end(),
           Storage_splicing_yaw.begin(), Storage_splicing_yaw.end(),
           std::back_inserter(all_yaw[unit_id]),
           [](const GimbalInformation& a, const GimbalInformation& b) {
               return a.yaw_stamp < b.yaw_stamp;});
      auto it_compare= std::find_if(
        all_yaw[unit_id].begin(), 
        all_yaw[unit_id].end(), 
        [](const auto& entry) {
            return (entry.next_armor_id >= 1);});
      compare_trtime = it_compare->yaw_stamp.seconds();
     }
  }
  else 
  {
  rclcpp::Duration duration(std::chrono::milliseconds(2));
  compare_time = compare_time - duration;
  for(size_t i=0;i<trajectory_armor.size()-1;i++)
  { 
  if(trajectory_armor[i].yaw_stamp.seconds() <= compare_time.seconds())
    {
      continue;
    }
  if(trajectory_armor[i].next_armor_id != trajectory_armor[i+1].next_armor_id)
    {
      TP instance(500);
      state(0) = trajectory_armor[i].yaw;
      state(1) = trajectory_armor[i+1].yaw;                                           
      state(2) = trajectory_armor[i].yaw_rate;
      state(3) = trajectory_armor[i+1].yaw_rate;
      state(4) = 0.0;
      state(5) = 0.0;
      double t;
      for(size_t j= i+1;j<trajectory_armor.size()-1;j++)
      {
        if(j >=trajectory_armor.size()-1) break;
      if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
        {
          t =trajectory_armor[j].yaw_stamp.seconds() - trajectory_armor[i+1].yaw_stamp.seconds();
          break;
        }
      }
      double trajectory_time;
      trajectory_time = trajectory_armor[i+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
      instance.PlanTrajectory(state,trajectory_time);
      instance.MaxAccel();
      double max_accel = instance.GetMaxAccel();
      if ((max_accel <= 70.0) &&(t >=shoot_params_.stop_fire_time))
      {
        compare_time = trajectory_armor[i+2].yaw_stamp;
        tr_time_que.emplace_back(trajectory_armor[i].yaw_stamp,trajectory_armor[i+1].yaw_stamp);
      }
      else
      {
        for(size_t j= i+1;j<trajectory_armor.size()-2;j++)
        {
          if(j >=trajectory_armor.size()-2) break;
          if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
          {
          state(1) = trajectory_armor[j+1].yaw;
          state(3) = trajectory_armor[j+1].yaw_rate;
          double t_predict;
          for(size_t k= j+1;k<trajectory_armor.size()-1;k++) 
          { 
            if(k >=trajectory_armor.size()-1) break;
            if(trajectory_armor[k].next_armor_id !=trajectory_armor[k+1].next_armor_id )
            {
            t_predict =trajectory_armor[k].yaw_stamp.seconds() - trajectory_armor[j+1].yaw_stamp.seconds();
            break;
            }
          }
          double trajectory_time_double = trajectory_armor[j+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
          instance.PlanTrajectory(state,trajectory_time_double );
          instance.MaxAccel();
          double max_accel_double = instance.GetMaxAccel();
          if ((max_accel_double <= 70.0) &&(t_predict >=shoot_params_.stop_fire_time))
          { 
          compare_time = trajectory_armor[j+2].yaw_stamp; 
          tr_time_que.emplace_back(trajectory_armor[i].yaw_stamp,trajectory_armor[j+1].yaw_stamp);
          break;
          }
          }
        }
      }
    }
  }
// 第二步找到轨迹
  for (const auto& tr_time_pair : tr_time_que) 
  {
    auto start_it = std::find_if(
          select_trajectory_armor.begin(), 
          select_trajectory_armor.end(), 
          [&tr_time_pair](const auto& entry) {
              return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.first.seconds())<1e-6);
          }
      );
    auto end_it = std::find_if(
          start_it, 
          select_trajectory_armor.end(), 
          [&tr_time_pair](const auto& entry) {
              return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.second.seconds())<1e-6);
          }
      );
    TP instance(500);
    state(0) = start_it->yaw;
    state(1) = end_it->yaw;
    state(2) = start_it->yaw_rate;
    state(3) = end_it->yaw_rate;
    state(4) = 0.0;
    state(5) = 0.0;
    double trajectory_time = end_it->yaw_stamp.seconds() - start_it->yaw_stamp.seconds();
    instance.PlanTrajectory(state,trajectory_time);
    instance.MaxAccel();
    for (auto current_it = start_it+1; current_it < end_it; ++current_it) 
    {
      double yaw =instance.Update(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
      double rate = instance.GetVelocity(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
      double accel = instance.GetAcceleration(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
      auto it_find_repeat = std::find_if(
        trajectory_armor.begin(), 
        trajectory_armor.end(), 
        [&current_it](const auto& entry) {
            return (std::abs(entry.yaw_stamp.seconds() - current_it->yaw_stamp.seconds())) < 1e-6;
        }
    );
      if((it_find_repeat != trajectory_armor.end())&&( current_it != start_it))
      { 
        it_find_repeat-> yaw_rate=rate;
        it_find_repeat->yaw =yaw;
        it_find_repeat->yaw_accel =accel;
        it_find_repeat->next_armor_id =-1;
      }
      else
      {
      Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,rate,yaw,accel,-1);
      }
    }
  }
    //   第三步拼接
  std::merge(
        trajectory_armor.begin(), trajectory_armor.end(),
        Storage_splicing_yaw.begin(), Storage_splicing_yaw.end(),
        std::back_inserter(all_yaw[unit_id]),
        [](const GimbalInformation& a, const GimbalInformation& b) {
            return a.yaw_stamp < b.yaw_stamp;});
  auto it_compare= std::find_if(
    all_yaw[unit_id].begin(), 
    all_yaw[unit_id].end(), 
    [](const auto& entry) {
        return (entry.next_armor_id >= 1);});
    compare_trtime= it_compare->yaw_stamp.seconds();
  }
  ready_tr_yaw[unit_id].clear();
  ready_tr_yaw[unit_id].reserve(1000);

  for(size_t i=0;i<all_yaw[unit_id].size();i++)
  { 
   double rate;
   if(i != 0)
   {
   rate = (all_yaw[unit_id][i].yaw -all_yaw[unit_id][i-1].yaw) / (all_yaw[unit_id][i].yaw_stamp.seconds() -all_yaw[unit_id][i-1].yaw_stamp.seconds());
   }
   else
   {
   rate = (all_yaw[unit_id][i+1].yaw -all_yaw[unit_id][i].yaw) / (all_yaw[unit_id][i+1].yaw_stamp.seconds() -all_yaw[unit_id][i].yaw_stamp.seconds());
   }
   ready_tr_yaw[unit_id].emplace_back(all_yaw[unit_id][i].yaw_stamp,rate,all_yaw[unit_id][i].yaw,all_yaw[unit_id][i].yaw_accel,all_yaw[unit_id][i].next_armor_id);

  }
  } 
}
double linearInterpolation(double x0, double y0, double x1, double y1, double x) 
{
  return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}
FireControlNode::SpinResultUnit FireControlNode::get_yaw(rclcpp::Time time)
{ 

  if (id_lock_ == -1) return SpinResultUnit();
  if (spinning_target_status_.tracked_units.empty()) return SpinResultUnit();
  if (!spinning_target_status_.tracked_units.at(id_lock_).is_tracked) return SpinResultUnit();
 
  if(all_yaw[id_lock_].empty()) return SpinResultUnit();
  if(select_pitch[id_lock_].empty()) return SpinResultUnit();
  
  SpinResultUnit result;
  auto it_yaw = std::find_if(
    all_yaw[id_lock_].begin(), 
    all_yaw[id_lock_].end(), 
    [&time](const auto& entry) {
        return entry.yaw_stamp.seconds() >= time.seconds();
    }
    );

  auto it_pitch = std::find_if(
    select_pitch[id_lock_].begin(), 
    select_pitch[id_lock_].end(), 
    [&time](const auto& entry) {
        return entry.yaw_stamp.seconds() >= time.seconds();
    }
    );
  const auto& left_yaw_data = *(it_yaw-1);   
  const auto& right_yaw_data = *it_yaw; 
  double x0_yaw = left_yaw_data.yaw_stamp.seconds(); 
  double y0_yaw = left_yaw_data.yaw;  
  double x1_yaw = right_yaw_data.yaw_stamp.seconds(); 
  double y1_yaw = right_yaw_data.yaw; 

  const auto& left_pitch_data = *(it_pitch-1);   
  const auto& right_pitch_data = *it_pitch; 
  double x0_pitch = left_pitch_data.yaw_stamp.seconds(); 
  double y0_pitch= left_pitch_data.yaw;  
  double x1_pitch = right_pitch_data.yaw_stamp.seconds(); 
  double y1_pitch = right_pitch_data.yaw;
  double id_0 = left_pitch_data.next_armor_id;
  double id_1 = right_pitch_data.next_armor_id;

  if((it_yaw+25)->next_armor_id != -1)  select_id = 1; //2ms加一次可以修改
  else select_id = 2;

  result.aim_yaw = linearInterpolation(x0_yaw,y0_yaw,x1_yaw,y1_yaw,time.seconds());
  if(id_0 != id_1) result.aim_pitch=  y1_pitch;
  else result.aim_pitch = linearInterpolation(x0_pitch,y0_pitch,x1_pitch,y1_pitch,time.seconds());

  return result;
 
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

void FireControlNode::left_camera_callback(const rm_msg::Units& units)
{
  left_camera_units_ = units;
}
void FireControlNode::right_camera_callback(const rm_msg::Units& units)
{
  right_camera_units_ = units;
}
void FireControlNode::back_camera_callback(const rm_msg::Units& units)
{
  back_camera_units_ = units;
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

FireControlNode::TrackerModelType  FireControlNode::chooseTrackerModel(const FireControlNode::LinearResultUnit& linear_target, const FireControlNode::SpinResultUnit& spinning_target)
{
  if(spinning_target.is_ok == false && linear_target.is_ok == false)
  {
    id_lock_ = -1;
    model_type = TrackerModelType::CV_MODEL;
    sendHealthCheck();
    return TrackerModelType::EMPTY;
  }
  else if(spinning_target.is_ok == true && linear_target.is_ok == false)
  {
    model_type = TrackerModelType::SPINNING_MODEL;
  }
  else if(spinning_target.is_ok == false && linear_target.is_ok == true)
  {
    model_type = TrackerModelType::CV_MODEL;
  }
  else if(spinning_target.is_ok == true && linear_target.is_ok == true)
  {
    const double spinSpeed = std::abs(spinning_target.aim_armor_hit_state.dtheta);
    const int recentLinearChangeCnt = linear_chi_change_time_.at(id_lock_).size();
    bool isCVModel = (model_type == TrackerModelType::CV_MODEL);
    if (
      recentLinearChangeCnt >= (isCVModel ? shoot_params_.change_threshold_up : shoot_params_.change_threshold_down) &&
      spinSpeed >= (isCVModel ? shoot_params_.speed_threshold_up : shoot_params_.speed_threshold_down))
    {
      model_type = TrackerModelType::SPINNING_MODEL;
    }
    else 
    {
      model_type = TrackerModelType::CV_MODEL;
    }
  }
  return model_type;
}

void FireControlNode::updateTargetFromCVModel(const FireControlNode::LinearResultUnit& linear_target, const EulerAngle& now_gimbal, EulerAngle& target_gimbal, DownloadCMD_1& send_packet,  FireControlNode::FireCommand& fire_command)
{
  target_gimbal.yaw = linear_target.aim_yaw;
  target_gimbal.pitch = linear_target.aim_pitch;

  target_gimbal.yaw   += deg2rad(shoot_params_.yaw_offset);
  target_gimbal.pitch += deg2rad(shoot_params_.pitch_offset);

  Eigen::Vector3d aim_armor_target{};
  {
    const auto s = linear_target_status_.tracked_units.at(id_lock_).tracked_armor.target_state;
    aim_armor_target.x() = s.x + s.dx * linear_target.bullet_flight_time;
    aim_armor_target.y() = s.y + s.dy * linear_target.bullet_flight_time;
    aim_armor_target.z() = s.z + s.dz * linear_target.bullet_flight_time;
  }

  // 装甲板大小 "Small" "Big"
  const std::string aim_armor_size = linear_target_status_.tracked_units.at(id_lock_).unit_type;
  const double aim_target_horizontal_dist = std::sqrt(aim_armor_target.x()*aim_armor_target.x() + aim_armor_target.y()*aim_armor_target.y());

  const EulerAngle gimbal_orientation_range = getAllowableRange(
        aim_target_horizontal_dist,
        (aim_armor_size == "Small") ? ArmorSize::SMALL : ArmorSize::BIG);

      const bool is_gimbal_orientation_in_allowable_range =
        isGimbalOrientationInAllowableRange(
          target_gimbal,
          now_gimbal,
          gimbal_orientation_range);
      // 下位机做具体限制
      EulerAngle gimbal_orientation_range_slave_limit = gimbal_orientation_range;
      gimbal_orientation_range_slave_limit.pitch = gimbal_orientation_range.pitch;
      gimbal_orientation_range_slave_limit.yaw   = gimbal_orientation_range.yaw;
      send_packet.pitch_allow_range = gimbal_orientation_range_slave_limit.pitch;
      send_packet.yaw_allow_range = gimbal_orientation_range_slave_limit.yaw;

      const bool is_bullet_flight_time_in_range = linear_target.bullet_flight_time < shoot_params_.max_bullet_flight_time;

      const auto tracker_stamp = linear_target_status_.tracked_units.at(id_lock_).header.stamp;
      const double target_valid_time = (this->now() - tracker_stamp).seconds();
      const bool is_target_valid_time_in_range = target_valid_time < shoot_params_.target_valid_for_fire_time;

      if (
        is_bullet_flight_time_in_range &&
        is_target_valid_time_in_range 
        )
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
       send_packet.yaw_speed = static_cast<float>(linear_target.speed);
}

void FireControlNode::updateTargetFromSpinningModel(FireControlNode::SpinResultUnit& spinning_target,const EulerAngle& now_gimbal, EulerAngle& target_gimbal,  DownloadCMD_1& send_packet, FireControlNode::FireCommand& fire_command)
{
  if(std::abs(spinning_target.hit_state.dtheta) > (shoot_params_.gimbal_follow_target ? shoot_params_.spinning_speed_threshold_up : shoot_params_.spinning_speed_threshold_down))
  {
    shoot_params_.gimbal_follow_target = false;
    spinning_target.speed =0.0;
  }
  else
  {
    shoot_params_.gimbal_follow_target = true; 
  }

  getTargetState4SpinningModel( target_gimbal, spinning_target);
  target_gimbal.yaw   += deg2rad(shoot_params_.yaw_offset);
  target_gimbal.pitch += deg2rad(shoot_params_.pitch_offset);
  
  // 装甲板大小 "Small" "Big"
  const std::string aim_armor_size = spinning_target_status_.tracked_units.at(id_lock_).armor_size;

  const double aim_target_horizontal_dist =
        std::sqrt(
          spinning_target.aim_armor_hit_state.center_x * spinning_target.aim_armor_hit_state.center_x +
          spinning_target.aim_armor_hit_state.center_y * spinning_target.aim_armor_hit_state.center_y);

  const EulerAngle gimbal_orientation_range = getAllowableRange(
        aim_target_horizontal_dist,
        (aim_armor_size == "Small") ? ArmorSize::SMALL : ArmorSize::BIG);

  // 下位机做具体限制
  EulerAngle gimbal_orientation_range_slave_limit = gimbal_orientation_range;
  gimbal_orientation_range_slave_limit.pitch = gimbal_orientation_range.pitch *1.3;
  gimbal_orientation_range_slave_limit.yaw   = gimbal_orientation_range.yaw * 1.2;
  send_packet.pitch_allow_range = gimbal_orientation_range_slave_limit.pitch;
  send_packet.yaw_allow_range = gimbal_orientation_range_slave_limit.yaw;

  const auto tracker_stamp = spinning_target_status_.tracked_units.at(id_lock_).header.stamp;
  const double target_valid_time = (this->now() - tracker_stamp).seconds();
  const bool is_target_valid_time_in_range =
        target_valid_time < shoot_params_.target_valid_for_fire_time;

  const bool is_relative_angle_in_range = spinning_target.relativeAngle < deg2rad(55);

  const bool is_bullet_flight_time_in_range =
        spinning_target.bullet_flight_time < shoot_params_.max_bullet_flight_time;
  if (
      is_target_valid_time_in_range &&
      is_relative_angle_in_range &&
      is_bullet_flight_time_in_range&&
      !shoot_params_.is_waiting_for_target 
      )
  {
    fire_command = FireCommand::OPEN_FIRE;
  }

  const auto& dist_s = spinning_target.aim_armor_hit_state;
  const double dist = std::sqrt(
        dist_s.center_x*dist_s.center_x+
        dist_s.center_y*dist_s.center_y+
        dist_s.center_z*dist_s.center_z);
  if (dist < shoot_params_.hight_shoot_dist)
  {
    send_packet.shoot_frequency = static_cast<uint8_t>(shoot_freq_.max);
  }
  else
  {
    send_packet.shoot_frequency = static_cast<uint8_t>(shoot_freq_.mid);
  }
  send_packet.yaw_speed = static_cast<float>(spinning_target.speed);
}

void FireControlNode::getGimbalYaw(const Eigen::Vector3d &aim_position, SpinResultUnit &result)
{
  // 获取目标旋转中心坐标
  Eigen::Vector2d target_center(result.hit_state.center_x, result.hit_state.center_y);
  
  // 计算从旋转中心指向我方的向量（射击方向）
  Eigen::Vector2d center_to_self_vec(-result.hit_state.center_x, -result.hit_state.center_y);
  
  // 计算从旋转中心指向装甲板的向量
  Eigen::Vector2d center_to_armor_vec(aim_position.x() - result.hit_state.center_x, 
                                      aim_position.y() - result.hit_state.center_y);
  
  // 将向量标准化为单位向量
  center_to_self_vec.normalize();
  center_to_armor_vec.normalize();

   // 计算装甲板朝向与射击路线的夹角
  double armor_relative_angle = acos(center_to_self_vec.dot(center_to_armor_vec));

  result.aim_hit_predict_state = updateSpinStatus(result.aim_armor_hit_state ,0.05);
  Eigen::Vector2d predict_fire_center_to_self_vec(-result.aim_hit_predict_state.center_x, -result.aim_hit_predict_state.center_y);
  Eigen::Vector3d predict_fire_aim_position{}; // 瞄准的虚拟点
  const auto& s = result.aim_hit_predict_state;
  predict_fire_aim_position.x() = s.center_x - s.r1 * cos(s.theta);
  predict_fire_aim_position.y() = s.center_y - s.r1 * sin(s.theta);
  predict_fire_aim_position.z() = s.z1;
  Eigen::Vector2d predict_fire_center_to_armor_vec(predict_fire_aim_position.x() - s.center_x, 
                                      predict_fire_aim_position.y() - s.center_y);
  predict_fire_center_to_self_vec.normalize();
  predict_fire_center_to_armor_vec.normalize();
  // 计算装甲板朝向与射击路线的夹角
  double predict_fire_armor_relative_angle = acos(predict_fire_center_to_self_vec.dot(predict_fire_center_to_armor_vec));
 
  // 根据目标类型设置角度阈值
  double angle_threshold;
  if (spinning_target_status_.tracked_units.at(id_lock_).unit_type == "Outpost")
  {
    // 前哨站使用50度阈值，根据旋转方向选择正负
    angle_threshold = deg2rad(result.hit_state.dtheta > 0 ? -50.0 : 50.0);
  }
  else
  {
    // 其他目标使用30度阈值，根据旋转方向选择正负
    angle_threshold = deg2rad(result.hit_state.dtheta > 0 ? -30.0 : 30.0);
  }

  // 判断装甲板角度是否在可接受范围内
  if (std::abs(armor_relative_angle) <= std::abs(angle_threshold))
  {
    // 装甲板朝向合适，直接瞄准当前装甲板位置
    shoot_params_.is_waiting_for_target = false;  // 允许开火
    result.aim_yaw = std::atan2(aim_position.y(), aim_position.x());
  }
  else
  {
    shoot_params_.is_waiting_for_target = true;  // 等待装甲板转过来，暂不开火
    result.speed =0.0;
    // 装甲板角度过大，预测瞄准装甲板将要转到的位置
    Eigen::Rotation2D<double> rotation_matrix(angle_threshold);
    // 计算预测的装甲板位置向量
    Eigen::Vector2d predicted_armor_vec = rotation_matrix * center_to_self_vec * result.hit_state.r1;
    // 计算预测的装甲板绝对位置
    Eigen::Vector2d predicted_armor_position = target_center + predicted_armor_vec;
    // 瞄准预测位置
    result.aim_yaw = std::atan2(predicted_armor_position.y(), predicted_armor_position.x());
  }

  //开火判断
  if (std::abs(predict_fire_armor_relative_angle) <= std::abs(angle_threshold))
  {
    shoot_params_.is_waiting_for_target = false;  // 允许开火
  }
  else
  {
 
  }
}


void FireControlNode::getTargetState4SpinningModel(EulerAngle& target_gimbal, const FireControlNode::SpinResultUnit& spinning_target)
{
  //失败版轨迹规划，有问题的代码，先不对他进行修改
  // double aim_armor_yaw{};
  // if(shoot_params_.is_trajectory)
  // {
  //   const auto spinning_trajectory_target = get_yaw(this->now()); // TODO: 有问题
  //   target_gimbal_orientation.pitch = spinning_trajectory_target.aim_pitch;
  //   target_gimbal_orientation.yaw = spinning_trajectory_target.aim_yaw;
  //   aim_armor_yaw = spinning_trajectory_target.aim_yaw;
  // }
  // else
  // {
  //   target_gimbal_orientation.pitch = spinning_target.aim_pitch;
  //   target_gimbal_orientation.yaw = spinning_target.aim_yaw;
  //   aim_armor_yaw = spinning_target.aim_yaw;
  // }
  const double aim_center_yaw = std::atan2(
    spinning_target.aim_armor_hit_state.center_y,
    spinning_target.aim_armor_hit_state.center_x);
  if(shoot_params_.gimbal_follow_target == true)
  {
    target_gimbal.yaw = spinning_target.aim_yaw;
    target_gimbal.pitch = spinning_target.aim_pitch;
  } 
  else if(shoot_params_.gimbal_follow_target == false )
  {
    target_gimbal.yaw = std::atan2(
                            spinning_target.aim_armor_hit_state.center_y,
                            spinning_target.aim_armor_hit_state.center_x);
    target_gimbal.pitch = spinning_target.aim_pitch;
  } 

  if constexpr (ROBOT_TYPE == RobotType::Hero)
  {
    target_gimbal.yaw = aim_center_yaw;
  }

}
}  // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::FireControlNode)