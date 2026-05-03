#include "fire_control_package/fire_control_node.hpp"
#include <bitset>
namespace rm
{
FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Fire Control Node start...");

  RCLCPP_WARN(this->get_logger(), "ROBOT ID is %s", getEnumValueNameString<ROBOT_TYPE>().c_str());
  const rclcpp::Time now_time = this->get_clock()->now();

  getyawstart_time = now_time;
  last_rune_fire_time_ = now_time - rclcpp::Duration::from_seconds(10.0);
  last_rune_track_time_ = now_time;
  rune_track_start_time_ = this->now();
  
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
  }
  
  control_gimbal_timer_ =
    this->create_wall_timer(2ms, std::bind(&FireControlNode::controlGimbalCallback, this));
  update_param_timer_ =
    this->create_wall_timer(500ms, std::bind(&FireControlNode::updateParams, this));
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

    /*
      TODO: 待查, 该功能存在问题, 暂时注释掉
      if (result.hit_state.dtheta > M_PI)  // 如果转速很高, 考虑使用转向本车的装甲板
      {
        for (int armor_id = 0; armor_id < armor_cnt; ++armor_id)
        {
          Eigen::Vector2d odom_2_center(result.hit_state.center_x, result.hit_state.center_y);
          const Eigen::Vector2d odom_2_armor(armor[armor_id][0], armor[armor_id][1]);
          Eigen::Vector2d armor_2_center = (odom_2_center - odom_2_armor).normalized();
          odom_2_center.normalize();
          armor_2_center.normalize();

          const double dot = odom_2_center.dot(armor_2_center);
          const double cross = odom_2_center[0] * armor_2_center[1] - odom_2_center[1] * armor_2_center[0];

          if (dot < 0) continue;

          const double allow_angle_range = deg2rad(55);
          const double sin_allow_angle_range = std::sin(allow_angle_range);
          if (result.hit_state.dtheta > 0)
          {
            if (-1 <= cross && cross <= sin_allow_angle_range)
            {
              armor_aim_idx = armor_id;
              break;
            }
          }
          else
          {
            if (-sin_allow_angle_range <= cross && cross <= 1)
            {
              armor_aim_idx = armor_id;
              break;
            }
          }
        }
      }
    */
    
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
  // Protect
  if (!rune_target_status_.is_tracked) return RuneResultUnit();
  
  RuneResultUnit result;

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
    fire_command = FireCommand::CEASE_FIRE;

    const double rune_yaw_offset = 0.0;
    const double rune_pitch_offset = 0.0;

    if (rune_target_status_.is_tracked)
    {
      const auto rune_target = computeRuneAim();

      if (rune_target.is_ok)
      {
        target_gimbal_orientation.yaw =
          rune_target.aim_yaw + deg2rad(rune_yaw_offset);
        target_gimbal_orientation.pitch =
          rune_target.aim_pitch + deg2rad(rune_pitch_offset);

        target_gimbal_orientation.yaw   += deg2rad(shoot_params_.yaw_offset);
        target_gimbal_orientation.pitch += deg2rad(shoot_params_.pitch_offset);

        const bool is_gimbal_orientation_in_allowable_range =
          isGimbalOrientationInAllowableRange(
            target_gimbal_orientation,
            now_gimbal_orientation,
            EulerAngle{0.0, deg2rad(1.5), deg2rad(1.5)}
          );

        const bool can_fire_again =
          (this->now() - last_rune_fire_time_).seconds() >= 0.8;//save bullet

        const bool track_over =
          (this->now() - rune_track_start_time_).seconds() >= 0.15;

        if (is_gimbal_orientation_in_allowable_range && can_fire_again && track_over)
        {
          fire_command = FireCommand::OPEN_FIRE;
          last_rune_fire_time_ = this->now();
        }
      }
      else
      {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 500,
          "Rune aim computation failed.");
      }
    }
    else
    {
    rune_track_start_time_ = this->now();
    fire_command = FireCommand::CEASE_FIRE;

    // const double no_track_time =
    //   (this->now() - last_rune_track_time_).seconds();

    // const bool yaw_is_small =
    //   std::abs(now_gimbal_orientation.yaw) < deg2rad(10.0);

    // if (no_track_time > 0.1 && yaw_is_small)
    // {
    //   target_gimbal_orientation.yaw = 20.0;

    //   RCLCPP_WARN_THROTTLE(
    //     this->get_logger(), *this->get_clock(), 500,
    //     "Rune lost >0.1s and yaw is small, yaw return to center.");
    // }//6m实测不需要回中
  }
}
    else
    {
      RCLCPP_ERROR(this->get_logger(), "Unknown Autoaim Mode");
      return;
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
  send_packet.yaw_I=0.0f;
  std::copy(
    reinterpret_cast<uint8_t *>(&send_packet),
    reinterpret_cast<uint8_t *>(&send_packet) + sizeof(send_packet), serial_data.data.begin());
  
  send_serial_data_->publish(serial_data);
}

void FireControlNode::feelGimbalCallback()
{
  // Remove timeout units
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
    }
    else if (!is_units_empty(right_camera_units_))
    {
      units = right_camera_units_;
      yaw_offset = -M_PI / 2.0;
    }
    else if (!is_units_empty(back_camera_units_))
    {
      units = back_camera_units_;
      yaw_offset = M_PI;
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
  send_packet.yaw_I=0.0f;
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
  try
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
    return {0.0, -INFINITY, INFINITY};
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
    return {0.0, -INFINITY, INFINITY};
  }
  return {0.0, -INFINITY, INFINITY};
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
  /*
    失败版轨迹规划，有问题的代码，先不对他进行修改
    double aim_armor_yaw{};
    if(shoot_params_.is_trajectory)
    {
      const auto spinning_trajectory_target = get_yaw(this->now()); // TODO: 有问题
      target_gimbal_orientation.pitch = spinning_trajectory_target.aim_pitch;
      target_gimbal_orientation.yaw = spinning_trajectory_target.aim_yaw;
      aim_armor_yaw = spinning_trajectory_target.aim_yaw;
    }
    else
    {
      target_gimbal_orientation.pitch = spinning_target.aim_pitch;
      target_gimbal_orientation.yaw = spinning_target.aim_yaw;
      aim_armor_yaw = spinning_target.aim_yaw;
    }
  */
  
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