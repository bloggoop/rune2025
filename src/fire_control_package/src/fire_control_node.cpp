#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Fire Control Node start...");
  RCLCPP_WARN(this->get_logger(), "ROBOT ID is %d", ROBOT_TYPE);

  autoaim_mode_ = this->declare_parameter<std::string>("autoaim_mode", "normal");
  enemy_sentry_invincible_ = this->declare_parameter<bool>("enemy_sentry_invincible", true);
  allow_attack_outpost_ = this->declare_parameter<bool>("allow_attack_outpost", true);
  lock_mode_ = this->declare_parameter<int>("lock_mode", 0);
  this->declare_parameter<double>("min_switch_time", 5.0e-3);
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



  using namespace std::chrono_literals;
  control_gimbal_timer_ =
    this->create_wall_timer(10ms, std::bind(&FireControlNode::controlGimbalCallback, this));
  update_param_timer_ =
    this->create_wall_timer(500ms, std::bind(&FireControlNode::updateParams, this));

  rclcpp::PublisherOptions send_options;
  send_options.callback_group = send_serial_group_;
  send_serial_data_ = this->create_publisher<drivers_interfaces::msg::SerialData>(
    "/driver/serial/send", 10, send_options);

  pub_debug_yaw_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/expectYaw", 10);
  pub_debug_pitch_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/expectPitch", 10);
  pub_debug_spin_aimx_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/spin/aimX", 10);
  pub_debug_spin_aimy_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/spin/aimY", 10);
  pub_debug_spin_aimz_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/spin/aimZ", 10);
  pub_debug_spin_aimyaw_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/spin/aimYaw", 10);
  pub_debug_spin_shootid_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/spin/aimShootId", 10);

  // TF2
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_buffer_->setUsingDedicatedThread(true);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  tf2_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf2_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
}

void FireControlNode::updateParams()
{
  autoaim_mode_ = this->get_parameter("autoaim_mode").as_string();
  enemy_sentry_invincible_ = this->get_parameter("enemy_sentry_invincible").as_bool();
  allow_attack_outpost_ = this->get_parameter("allow_attack_outpost").as_bool();
  lock_mode_ = this->get_parameter("lock_mode").as_int();
}

FireControlNode::LinearResultUnit FireControlNode::computeLinearAim()
{
  if (id_lock_ == -1) return LinearResultUnit();
  if (linear_target_status_.tracked_units.empty()) return LinearResultUnit();
  if (!linear_target_status_.tracked_units.at(id_lock_).is_tracked) return LinearResultUnit();

  const auto trackS = linear_target_status_.tracked_units.at(id_lock_).tracked_armor.target_state;
  const auto trackT = linear_target_status_.tracked_units.at(id_lock_).header.stamp;
  const double dt = (this->now() - trackT).seconds();
  auto nows = updateLinearStatus(trackS, dt);

  // wait to be calculated
  double bullet_fly_time{0};
  double pitch;
  autoaim_sys_interfaces::msg::TargetState ss;
  constexpr int steps_num = 3;
  for (int step = 0; step < steps_num; ++step)
  {
    ss =
      updateLinearStatus(nows, PARAM.shoot_delay_time + PARAM.serial_delay_time + bullet_fly_time);

    const double h_dist = std::sqrt(ss.x*ss.x + ss.y*ss.y);
    pitch = bullet_solve_->bulletCompensation(
      h_dist, ss.z, 0, PARAM.bullet_speed, bullet_fly_time);
  }
  LinearResultUnit res;
  res.ok = true;
  res.status = ss;
  res.nowStamp =
    static_cast<rclcpp::Time>(trackT)
    + rclcpp::Duration::from_seconds(dt)
    + rclcpp::Duration::from_seconds(bullet_fly_time + PARAM.shoot_delay_time + PARAM.serial_delay_time);
  res.pitch = pitch;
  res.yaw = std::atan2(ss.y, ss.x);
  res.flightTime = bullet_fly_time;
  return res;
}
FireControlNode::SpinResultUnit FireControlNode::computeSpinningAim()
{
  if (id_lock_ == -1) return SpinResultUnit();
  if (spinning_target_status_.tracked_units.empty()) return SpinResultUnit();
  if (!spinning_target_status_.tracked_units.at(id_lock_).is_tracked) return SpinResultUnit();

  const auto trackType = spinning_target_status_.tracked_units.at(id_lock_).unit_type;
  const auto trackS = spinning_target_status_.tracked_units.at(id_lock_).spinning_state;
  const auto trackT = spinning_target_status_.tracked_units.at(id_lock_).header.stamp;
  const double dt = (this->now() - trackT).seconds();
  // 先存陀螺状态, 等后面选择装甲板后会修改为只包含该装甲板的状态
  auto nows = updateSpinStatus(trackS, dt);

  // wait to be calculated
  double bullet_fly_time{0};

  {  // 粗预测
    const auto ss =
      updateSpinStatus(nows, PARAM.shoot_delay_time + PARAM.serial_delay_time + bullet_fly_time);

    const double center_h_dist = std::sqrt(ss.center_x*ss.center_x + ss.center_y*ss.center_y);
    bullet_solve_->bulletCompensation(
      center_h_dist, ss.center_z, 0, PARAM.bullet_speed, bullet_fly_time);
  }
  {  // 选择装甲板
    Eigen::Vector4d armor[4];
    int armor_cnt = 0;
    int armor_aim_idx = -1;
    const auto ss =
      updateSpinStatus(nows, PARAM.shoot_delay_time + PARAM.serial_delay_time + bullet_fly_time);

    auto tmp = [ss](double angle, double r, double orgAngle)
    {
      // if (r < 0.15) r = 0.15;
      // if (r > 0.35) r = 0.35;
      r = std::clamp(r, 0., 1.);
      return Eigen::Vector4d(
        ss.center_x - r * std::cos(angle), ss.center_y - r * std::sin(angle), r, orgAngle);
    };
    if (
      trackType == "Hero" || trackType == "Engineer" || trackType == "Sentry" ||
      trackType == "ODWInfantry")
    {
      armor_cnt = 4;
      armor[0] = tmp(ss.theta, ss.r1, nows.theta);
      armor[1] = tmp(ss.theta + M_PI / 2, ss.r2, nows.theta + M_PI / 2);
      armor[2] = tmp(ss.theta + M_PI, ss.r1, nows.theta + M_PI);
      armor[3] = tmp(ss.theta - M_PI / 2, ss.r2, nows.theta - M_PI / 2);
    }
    if (trackType == "BalanceInfantry")
    {
      armor_cnt = 2;
      armor[0] = tmp(ss.theta, ss.r1, nows.theta);
      armor[1] = tmp(ss.theta + M_PI, ss.r1, nows.theta + M_PI);
    }
    if (trackType == "Outpost")
    {
      armor_cnt = 3;
      armor[0] = tmp(ss.theta, ss.r1, nows.theta);
      armor[1] = tmp(ss.theta + M_PI * 2 / 3, ss.r1, nows.theta + M_PI * 2 / 3);
      armor[2] = tmp(ss.theta - M_PI * 2 / 3, ss.r1, nows.theta - M_PI * 2 / 3);
    }
    if (ss.dtheta > M_PI)  // 如果转速很高, 考虑使用转向本车的装甲板
    {
      for (int i = 0; i < armor_cnt; ++i)
      {
        Eigen::Vector2d tarVec(ss.center_x, ss.center_y);
        Eigen::Vector2d armorVec(armor[i][0], armor[i][1]);
        armorVec = tarVec - armorVec;
        tarVec.normalize(), armorVec.normalize();
        const double tmpx = tarVec.dot(armorVec);
        const double tmpy = tarVec.x() * armorVec.y() - tarVec.y() * armorVec.x();
        if (tmpx < 0) continue;
        if (ss.dtheta > 0)
        {
          if (-1 <= tmpy && tmpy <= 0.71)
          {
            armor_aim_idx = i;
            break;
          }
        }
        else
        {
          if (-0.71 <= tmpy && tmpy <= 1)
          {
            armor_aim_idx = i;
            break;
          }
        }
      }
    }
    if (ss.dtheta < M_PI || armor_aim_idx == -1)
    {  // 转速很慢或者匹配不到转过来的装甲板
      double mind = std::numeric_limits<double>::infinity();
      int minid = -1;
      for (int armor_id = 0; armor_id < armor_cnt; ++armor_id)
      {
        const double armor_x = armor[armor_id][0];
        const double armor_y = armor[armor_id][1];
        const double sq_dist = armor_x*armor_x + armor_y*armor_y;
        if (sq_dist < mind)
        {
          mind = sq_dist;
          minid = armor_id;
        }
      }
      armor_aim_idx = minid;
    }
    // 懒得加其他变量了, 直接赋值给nows
    nows.r1 = armor[armor_aim_idx][2];
    nows.theta = armor[armor_aim_idx][3];

    std_msgs::msg::Float64 aim_id_msg;
    aim_id_msg.data = armor_aim_idx;
    pub_debug_spin_shootid_->publish(aim_id_msg);
  }
  autoaim_sys_interfaces::msg::SpinningState ss;
  double tmpx, tmpy, tmpz;
  double pitch;
  constexpr int steps_num = 2;
  for (int step = 0; step < steps_num; ++step)
  {
    ss = updateSpinStatus(nows, bullet_fly_time + PARAM.shoot_delay_time + PARAM.serial_delay_time);
    tmpx = ss.center_x - ss.r1 * cos(ss.theta);
    tmpy = ss.center_y - ss.r1 * sin(ss.theta);
    tmpz = ss.center_z;

    const double h_dist = std::sqrt(tmpx*tmpx + tmpy*tmpy);
    pitch = bullet_solve_->bulletCompensation(
      h_dist, tmpz, 0, PARAM.bullet_speed, bullet_fly_time);
  }
  // debug
  std_msgs::msg::Float64 aim_x_msg;
  std_msgs::msg::Float64 aim_y_msg;
  std_msgs::msg::Float64 aim_z_msg;
  std_msgs::msg::Float64 aim_yaw_msg;
  aim_x_msg.data = tmpx;
  aim_y_msg.data = tmpy;
  aim_z_msg.data = tmpz;
  aim_yaw_msg.data = ss.theta;
  pub_debug_spin_aimx_->publish(aim_x_msg);
  pub_debug_spin_aimy_->publish(aim_y_msg);
  pub_debug_spin_aimz_->publish(aim_z_msg);
  pub_debug_spin_aimyaw_->publish(aim_yaw_msg);

  // 计算该装甲板朝向与射击路线的角度
  Eigen::Vector2d tarVec(ss.center_x, ss.center_y);
  Eigen::Vector2d armorVec(tmpx, tmpy);
  armorVec = tarVec - armorVec;
  tarVec.normalize(), armorVec.normalize();
  const double rltA = acos(tarVec.dot(armorVec));

  SpinResultUnit res;
  res.ok = true;
  res.status = ss;
  res.nowStamp =
    static_cast<rclcpp::Time>(trackT)
    + rclcpp::Duration::from_seconds(dt)
    + rclcpp::Duration::from_seconds(bullet_fly_time + PARAM.shoot_delay_time + PARAM.serial_delay_time);
  res.relativeAngle = rltA;
  res.yaw = std::atan2(tmpy, tmpx);
  res.pitch = pitch;
  res.flightTime = bullet_fly_time;
  return res;
}

void FireControlNode::controlGimbalCallback()
{
  updateLockId();
  // 预测要击打的目标点
  Eigen::Vector3d aimObj;
  // 击打目标点需要的参数
  double pitch, flightTime, yaw;
  // 是否开火, 1 开火, -1 完全不能, 0 待确认;
  int doFire = 0;
  // 装甲板大小 "Small" "Big"
  std::string armorSize;
  // -1 nothing, 0 use linear, 1 use spin
  int useWhich = -1;
  auto sTar = computeSpinningAim();
  auto lTar = computeLinearAim();
  // 获取当前云台的角度
  const auto currentGimbal = getGimbalEulerAngle();
  DownloadCMD_1 send_packet;
  drivers_interfaces::msg::SerialData serial_data;

  // RCLCPP_INFO(this->get_logger(), "star %d  ltar %d", sTar.ok, lTar.ok);
  if (sTar.ok == false && lTar.ok == false) // 两个滤波器都没有对应编号的装甲板数据
  {
    //TODO: 修复自瞄与打符竞争串口问题
    id_lock_ = -1;
    send_packet.target_status = 0;
    send_packet.health_check = 1;
    serial_data.cmd = 1;
    serial_data.data.resize(sizeof(send_packet));
    std::copy(
      reinterpret_cast<uint8_t *>(&send_packet),
      reinterpret_cast<uint8_t *>(&send_packet) + sizeof(send_packet), serial_data.data.begin());
    send_serial_data_->publish(serial_data);
    return;
  }
  if (sTar.ok == true && lTar.ok == false) useWhich = 1;
  if (sTar.ok == false && lTar.ok == true) useWhich = 0;
  if (sTar.ok == true && lTar.ok == true) // 两个滤波器都有对应编号的装甲板数据
  {
    const double spinSpeed = sTar.status.dtheta;
    const double deltaTheta = std::abs(spinSpeed * lTar.flightTime);
    const int recentLinearChangeCnt = linear_chi_change_time_.at(id_lock_).size();
    if(recentLinearChangeCnt >= 16 || deltaTheta > deg2rad(40) || (deltaTheta > deg2rad(20) && id_lock_ == 6))
    {
      useWhich = 1;
    }
    else 
    {
      useWhich = 0;
    }
  }
  // RCLCPP_INFO(this->get_logger(), "useWhich: %d", useWhich);
  // useWhich = 0;


  if (useWhich == 1)
  {
    double objectyaw, center_yaw;
    pitch = sTar.pitch, objectyaw = sTar.yaw, flightTime = sTar.flightTime;
    const auto s = spinning_target_status_.tracked_units.at(id_lock_).spinning_state;
    aimObj.x() = s.center_x + s.center_dx * flightTime;
    aimObj.y() = s.center_y + s.center_dy * flightTime;
    aimObj.z() = s.center_z + s.center_dz * flightTime;
    armorSize = spinning_target_status_.tracked_units.at(id_lock_).unit_type;
    center_yaw = std::atan2(s.center_y, s.center_x);
    yaw = PARAM.gimbal_follow_target ? objectyaw : center_yaw;
    // TODO: Sentry Gimbal
    if (id_lock_ == 0 || id_lock_ == 5 || id_lock_ == 1)
    {
      yaw = objectyaw;
    }
    else
    {
      yaw = center_yaw;
    }

    const double aimObj_h_dist = std::sqrt(aimObj.x()*aimObj.x() + aimObj.y()*aimObj.y());
    const auto disE = distanceEvaluate(
      aimObj_h_dist, {0.0, pitch, objectyaw}, currentGimbal,
      armorSize == "Small" ? ArmorSize::SMALL : ArmorSize::BIG);
    const bool validE =
      (this->now() - spinning_target_status_.tracked_units.at(id_lock_).header.stamp).seconds() <
      PARAM.target_valid_for_fire_time;
    const auto angleE = sTar.relativeAngle < deg2rad(55);
    const bool bulletFlyE = flightTime < PARAM.max_bullet_flight_time;
    if (disE && angleE && bulletFlyE && validE)
      doFire = 1;
    else
      doFire = -1;

    const auto& dist_s = sTar.status;
    const double dist = std::sqrt(
      dist_s.center_x*dist_s.center_x+
      dist_s.center_y*dist_s.center_y+
      dist_s.center_z*dist_s.center_z
    );
    if (dist < PARAM.hight_shoot_dist)
    {
      send_packet.shoot_frequency = ShootFrequency::MAX_SHOOT_FREQ;
    }
    else
    {
      send_packet.shoot_frequency = ShootFrequency::MEDIUM_SHOOT_FREQ;
    }
  }
  if (useWhich == 0)
  {
    pitch = lTar.pitch, yaw = lTar.yaw, flightTime = lTar.flightTime;
    const auto s = linear_target_status_.tracked_units.at(id_lock_).tracked_armor.target_state;
    aimObj.x() = s.x + s.dx * flightTime;
    aimObj.y() = s.y + s.dy * flightTime;
    aimObj.z() = s.z + s.dz * flightTime;
    armorSize = linear_target_status_.tracked_units.at(id_lock_).unit_type;

    const double aimObj_h_dist = std::sqrt(aimObj.x()*aimObj.x() + aimObj.y()*aimObj.y());
    const int disE = distanceEvaluate(
      aimObj_h_dist, {0.0, pitch, yaw}, currentGimbal,
      armorSize == "Small" ? ArmorSize::SMALL : ArmorSize::BIG);
    const bool bulletFlyE = flightTime < PARAM.max_bullet_flight_time;
    const bool validE =
      (this->now() - linear_target_status_.tracked_units.at(id_lock_).header.stamp).seconds() <
      PARAM.target_valid_for_fire_time;
    if (disE == 1 && bulletFlyE && validE)
    {
      doFire = 1;
    }
    else
      doFire = -1;
    // RCLCPP_INFO(this->get_logger(), "Shoot ev: %d, %d, %d, %d", disE, bulletFlyE)s

    const auto& dist_s = lTar.status;
    const double dist = std::sqrt(
      dist_s.x*dist_s.x+
      dist_s.y*dist_s.y+
      dist_s.z*dist_s.z
    );
    if (dist < PARAM.hight_shoot_dist)
    {
      send_packet.shoot_frequency = ShootFrequency::MAX_SHOOT_FREQ;
    }
    else
    {
      send_packet.shoot_frequency = ShootFrequency::MEDIUM_SHOOT_FREQ;
    }
  }

  {  // debug
    std_msgs::msg::Float64 yaw_msg;
    std_msgs::msg::Float64 pitch_msg;
    yaw_msg.data = rad2deg(yaw);
    pitch_msg.data = rad2deg(pitch);
    pub_debug_yaw_->publish(yaw_msg);
    pub_debug_pitch_->publish(pitch_msg);
  }

  pitch += deg2rad(PARAM.pitch_offset);
  yaw += deg2rad(PARAM.yaw_offset);
  if (!std::isnormal(yaw) || !std::isnormal(pitch))
  {
    RCLCPP_ERROR(this->get_logger(), "FC Error. yaw: %lf, pitch: %lf", yaw, pitch);
    return;
  }
  {  // 给移动一个限幅
    Eigen::Vector2d tgYaw(cos(yaw), sin(yaw)), tgPitch(cos(pitch), sin(pitch));
    Eigen::Vector2d nwYaw(cos(currentGimbal.yaw), sin(currentGimbal.yaw));
    Eigen::Vector2d nwPitch(cos(currentGimbal.pitch), sin(currentGimbal.pitch));
    double yawdif = acos(tgYaw.dot(nwYaw));
    double pitchdif = acos(tgPitch.dot(nwPitch));
    if (nwYaw.x() * tgYaw.y() - nwYaw.y() * tgYaw.x() < 0) yawdif = -yawdif;
    if (nwPitch.x() * tgPitch.y() - nwPitch.y() * tgPitch.x() < 0) pitchdif = -pitchdif;

    if (abs(yawdif) > deg2rad(60) || abs(pitchdif) > deg2rad(30))
    {
      yaw = currentGimbal.yaw;
      pitch = currentGimbal.pitch;
    }
    else
    {
      yawdif = std::clamp(yawdif, deg2rad(-16.), deg2rad(16.));
      pitchdif = std::clamp(pitchdif, deg2rad(-11.), deg2rad(11.));
      yaw = currentGimbal.yaw + yawdif;
      pitch = currentGimbal.pitch + pitchdif;
      if (M_PI < yaw) yaw -= 2 * M_PI;
      if (-M_PI > yaw) yaw += 2 * M_PI;
      if (M_PI < pitch) pitch -= 2 * M_PI;
      if (-M_PI > pitch) pitch += 2 * M_PI;
    }
  }

  send_packet.allow_shoot = (doFire == 1) ? 1U : 0U;
  // RCLCPP_INFO(this->get_logger(), "allow shoot: %d", send_packet.allow_shoot);
  
  // RCLCPP_INFO(this->get_logger(), "shoot: %d, freq: %d", send_packet.allow_shoot, send_packet.shoot_frequency);
  // send_packet.shoot_frequency = 7; // debug
  send_packet.yaw = static_cast<float>(yaw);
  send_packet.pitch = static_cast<float>(pitch);
  send_packet.health_check = 1;
  send_packet.target_status = 1;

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
  auto& ls = linear_target_status_;
  auto& ss = spinning_target_status_;

  // Prevent empty
  if (ls.tracked_units.empty() && ss.tracked_units.empty()) return;

  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    using namespace std::chrono_literals;
    auto& lsUnit = ls.tracked_units.at(unit_id);
    auto& ssUnit = ss.tracked_units.at(unit_id);
    if (lsUnit.is_tracked && (now_stamp - lsUnit.header.stamp).seconds() > PARAM.keep_look_time)
    {
      lsUnit.is_tracked = false;
    }
    if (ssUnit.is_tracked && (now_stamp - ssUnit.header.stamp).seconds() > PARAM.keep_look_time)
    {
      ssUnit.is_tracked = false;
    }
  }

  static_assert(ROBOT_TYPE == 0 || ROBOT_TYPE == 1 || ROBOT_TYPE == 2, "Unknown ROBOT_TYPE");
  if constexpr (ROBOT_TYPE == 0)
  {
    id_lock_ = getLockIdForSentry(id_lock_, now_stamp, ls, ss);
  }
  else if constexpr (ROBOT_TYPE == 1)
  {
    /* code */
  }
  else if constexpr (ROBOT_TYPE == 2)
  {
    /* code */
  }
  else
  {
    // TODO: Wait for compiler update fix.
    // static_assert(false, "Unknown ROBOT_TYPE");
  }
}

int FireControlNode::getLockIdForSentry
(int last_lock_id, const rclcpp::Time& now_stamp, const rm_msg::TrackedUnits& ls, const rm_msg::TrackedSpinningUnits& ss)
{
  int now_lock_id = -1;
  // 如果锁定过时，取消锁定
  if ((now_stamp - id_lock_stamp_).seconds() > PARAM.keep_look_time)
  {
    now_lock_id = -1;
  }

  // Update id_lock stamp
  const auto updateIdLockStamp =
  [&, this]()
  {
    // Protect id range
    if (now_lock_id < 0 || now_lock_id > 7)
    {
      RCLCPP_ERROR(this->get_logger(), "updateIdLockStamp: ID Lock Out of Range.");
      now_lock_id = -1;
      return;
    }
    if (
      ls.tracked_units.at(now_lock_id).is_tracked &&
      id_lock_stamp_ < ls.tracked_units.at(now_lock_id).header.stamp)
    {
      id_lock_stamp_ = ls.tracked_units.at(now_lock_id).header.stamp;
    }

    if (
      ss.tracked_units.at(now_lock_id).is_tracked &&
      id_lock_stamp_ < ss.tracked_units.at(now_lock_id).header.stamp)
    {
      id_lock_stamp_ = ss.tracked_units.at(now_lock_id).header.stamp;
    }
  };

  // 如果英雄已经被追踪了，优先锁定英雄
  if (ls.tracked_units.at(label_2_index.at("One")).is_tracked ||
      ss.tracked_units.at(label_2_index.at("One")).is_tracked)
  {
    now_lock_id = label_2_index.at("One");
    updateIdLockStamp();
    return now_lock_id;
  }

  // 如果已经锁定了敌方
  if (last_lock_id != -1)
  { // 则更新锁定的time stamp
    if (0 > last_lock_id || last_lock_id > 7)
    {
      RCLCPP_ERROR(this->get_logger(), "last_lock_id Out of Range.");
      return -1;
    }
    updateIdLockStamp();
  }
  else // 如果没有锁定敌方
  { // 寻找可以锁定的敌方
    double min_dist = std::numeric_limits<double>::infinity();
    int min_index = -1;
    for (int unit_id = 0; unit_id < 8; unit_id++)
    {
      // 不允许打前哨站
      if (unit_id == label_2_index.at("Outpost"))
      {
        if (!allow_attack_outpost_) continue;
      } 
      // 不允许打无敌哨兵
      // 读裁判系统有问题，强制不打
      if (unit_id == label_2_index.at("Sentry"))
      {
        continue;
      }
      
      const auto & lsUnit = ls.tracked_units.at(unit_id);
      const auto & ssUnit = ss.tracked_units.at(unit_id);

      // 信任线性模型收敛的距离
      const auto& target_state = lsUnit.tracked_armor.target_state;
      const auto& target_dist = std::sqrt(
        target_state.x*target_state.x+
        target_state.y*target_state.y+
        target_state.z*target_state.z);
      // 距离过远弹道差
      if (target_dist > PARAM.max_tracker_dist)
      {
        continue;
      }

      if (lsUnit.is_tracked)
      {
        const auto& s = lsUnit.tracked_armor.target_state;
        const double dist = std::sqrt(s.x*s.x + s.y*s.y + s.z*s.z);
        if (dist < min_dist)
        {
          min_dist = dist;
          min_index = unit_id;
        }
      }
      if (ssUnit.is_tracked)
      {
        const auto& s = ssUnit.spinning_state;
        const double dist = std::sqrt(s.center_x*s.center_x + s.center_y*s.center_y + s.center_z*s.center_z);
        if (dist < min_dist)
        {
          min_dist = dist;
          min_index = unit_id;
        }
      }
    }
    if (min_index == -1) return -1;
    now_lock_id = min_index;
    updateIdLockStamp();
  }

  return now_lock_id;
}

int FireControlNode::getLockIdForHero
(int last_lock_id, const rclcpp::Time& now_stamp, const rm_msg::TrackedUnits& ls, const rm_msg::TrackedSpinningUnits& ss)
{
  return getLockIdForSentry(last_lock_id, now_stamp, ls, ss);
}

int FireControlNode::getLockIdForInfantry
(int last_lock_id, const rclcpp::Time& now_stamp, const rm_msg::TrackedUnits& ls, const rm_msg::TrackedSpinningUnits& ss)
{
  return getLockIdForSentry(last_lock_id, now_stamp, ls, ss);
}

int FireControlNode::distanceEvaluate(
  double armor_distance, const EulerAngle & shoot_euler_angle,
  const EulerAngle & gimbal_eular_angle, ArmorSize armor_size)
{
  const auto & g = gimbal_eular_angle;
  const double half_height = (125.0 / 2.0) / 1e3;
  const double half_width = (armor_size == ArmorSize::SMALL ? 135.0 / 2.0 : 229.0 / 2.0) / 1e3;
  const double yaw_diff = std::abs(shoot_euler_angle.yaw - g.yaw);
  const double pitch_diff = std::abs(shoot_euler_angle.pitch - g.pitch);
  // RCLCPP_INFO(this->get_logger(), "yaw %.3f pitch %.3f", rad2deg(shoot_euler_angle.yaw), rad2deg(shoot_euler_angle.pitch));
  // RCLCPP_INFO(this->get_logger(), "gyaw %.3f gpitch %.3f", rad2deg(g.yaw), rad2deg(g.pitch));
  // RCLCPP_INFO(this->get_logger(), "yawdif %.3f pitchdif %.3f", rad2deg(yaw_diff), rad2deg(pitch_diff));
  const double pitch_range = std::atan2(half_height, armor_distance);
  const double yaw_range = std::atan2(half_width, armor_distance);
  // RCLCPP_INFO(this->get_logger(), "yaw range %.3f", rad2deg(yaw_range*PARAM.yaw_allow_dif));
  // RCLCPP_INFO(this->get_logger(), "FFFFF: %lf, %lf", yaw_diff, yaw_range * PARAM.yaw_allow_dif);
  if (yaw_diff > yaw_range * PARAM.yaw_allow_dif || pitch_diff > pitch_range * PARAM.pitch_allow_dif)
  {
    return 0;
  }
  return 1;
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
}
void FireControlNode::tracked_balance_spinning_unitsCallback(
  const rm_msg::TrackedSpinningUnits::ConstSharedPtr& balance_spinning_units)
{
  // only infantry 3 to 5
  for (int unit_id = 2; unit_id < 4; ++unit_id)
  {
    if (balance_spinning_units->tracked_units.at(unit_id).is_tracked)
    {
      spinning_target_status_.tracked_units.at(unit_id) = balance_spinning_units->tracked_units.at(unit_id);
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
    RCLCPP_INFO(this->get_logger(), "Size: %ld", linear_chi_change_time_.at(unit_id).size());
  }
  linear_target_status_ = *tracked_units;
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