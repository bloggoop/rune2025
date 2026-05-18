#include "information_package/information_node.hpp"

namespace rm
{
void InformationNode::HandleUploadCMD_1(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
  UploadCMD_1 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(1)",
      data.size(), sizeof(receive_packet));
    return;
  }
  std::copy(
    data.begin(),
    data.end(),
    reinterpret_cast<uint8_t *>(&receive_packet));

  // TF2 Publish
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = receive_stamp - rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1.0e-3);
  t.header.frame_id = "odom_frame";
  t.child_frame_id = "gimbal_frame";
  tf2::Quaternion q(receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
  q.normalize();
  t.transform.rotation = tf2::toMsg(q);
  tf2_broadcaster_->sendTransform(t);

  std_msgs::msg::Float64 dt, speed, heat;
  dt.data = receive_packet.INSTimeCost;
  speed.data = receive_packet.trigger_speed;
  heat.data = receive_packet.shoot_residual_heat;
  debug_dt_->publish(dt);
  debug_speed_->publish(speed);
  debug_heat_->publish(heat);

  modifyAutoAimMode(receive_packet.autoaim_mode);
}

void InformationNode::HandleUploadCMD_2(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
  UploadCMD_2 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(2)",
      data.size(), sizeof(receive_packet));
    return;
  }
  std::copy(
    data.begin(), data.end(),
    reinterpret_cast<uint8_t *>(&receive_packet));

  {
    // TF2 Publish
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = receive_stamp
    - rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1e-3);
    t.header.frame_id = "odom_frame";
    t.child_frame_id = "gimbal_frame";
    tf2::Quaternion q(receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
    q.normalize();
    t.transform.rotation = tf2::toMsg(q);
    tf2_broadcaster_->sendTransform(t);

    std_msgs::msg::Float64 dt, speed, heat;
    dt.data = receive_packet.INSTimeCost;
    speed.data = receive_packet.trigger_speed;
    heat.data = receive_packet.shoot_residual_heat;
    debug_dt_->publish(dt);
    debug_speed_->publish(speed);
    debug_heat_->publish(heat);
  }

  {
    sensor_msgs::msg::Imu imu_msg;

    std_msgs::msg::Float64 _dt;
    _dt.data = receive_packet.INSTimeCost;
    debug_dt_->publish(_dt);

    imu_msg.header.frame_id = "IMU";
    imu_msg.header.stamp =
      receive_stamp
      - rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1e-3);

    tf2::Quaternion q(receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
    q.normalize();

    imu_msg.orientation = tf2::toMsg(q);
    imu_msg.linear_acceleration.x = receive_packet.accel[0];
    imu_msg.linear_acceleration.y = receive_packet.accel[1];
    imu_msg.linear_acceleration.z = receive_packet.accel[2];
    imu_msg.angular_velocity.x = receive_packet.gyro[0];
    imu_msg.angular_velocity.y = receive_packet.gyro[1];
    imu_msg.angular_velocity.z = receive_packet.gyro[2];

    pub_imu_->publish(imu_msg);
  }

  modifyAutoAimMode(receive_packet.autoaim_mode);
}

void InformationNode::HandleUploadCMD_3(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
  RCL_UNUSED(receive_stamp);
  UploadCMD_3 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(3)",
      data.size(), sizeof(receive_packet));
    return;
  }
  std::copy(
    data.begin(),
    data.end(),
    reinterpret_cast<uint8_t *>(&receive_packet));
  
  modifyMyTeamColor(receive_packet.my_team_color);
}

void InformationNode::HandleUploadCMD_4(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
  RCL_UNUSED(receive_stamp);
  UploadCMD_4 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(4)",
      data.size(), sizeof(receive_packet));
    return;
  }
  std::copy(
    data.begin(),
    data.end(),
    reinterpret_cast<uint8_t *>(&receive_packet));
  
  modifyParameters(receive_packet.AllowToAttackOutpost,receive_packet.AllowToAttackEngineer);
  std::bitset<8> InvincibleState(receive_packet.InvincibleTarget);
  if(InvincibleState[0])
  {
    autoaim_sys_interfaces::msg::InvincibleState invincible_msg;
    invincible_msg.header.stamp = this->now();
    for(size_t i = 1; i < 7; i++)
    {
        invincible_msg.is_invincible[i-1] = InvincibleState[i];
    }
    pub_invincible_state_->publish(invincible_msg);
  }
}

void InformationNode::HandleUploadCMD_5(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
  RCL_UNUSED(receive_stamp);
  UploadCMD_5 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(5)",
      data.size(), sizeof(receive_packet));
    return;
  }
  std::copy(
    data.begin(),
    data.end(),
    reinterpret_cast<uint8_t *>(&receive_packet));

  RCLCPP_INFO(
    get_logger(),
    "bullet_id: %d, is_shoot_success: %d, is_reference_recv: %d, gimbal_pitch: %f, bullet_speed: %f, shoot_delay: %f",
    receive_packet.bullet_id,
    receive_packet.is_shoot_success,
    receive_packet.is_reference_recv,
    receive_packet.gimbal_pitch,
    receive_packet.bullet_speed,
    receive_packet.shoot_delay);
}

void InformationNode::HandleUploadCMD_6(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
  UploadCMD_6 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(6)",
      data.size(), sizeof(receive_packet));
    return;
  }
  std::copy(
    data.begin(),
    data.end(),
    reinterpret_cast<uint8_t *>(&receive_packet));
  
  // TF2 Publish
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = receive_stamp;
  t.header.frame_id = "gimbal_frame";
  t.child_frame_id = "big_gimbal_frame";

  // TODO: 电控关于坐标系的定义并不统一确定，这里需要修改!
  tf2::Quaternion q;
  q.setRPY(
    0.0,
    receive_packet.pitch_motor_angle,
    -receive_packet.yaw_motor_angle);
  q.normalize();
  t.transform.rotation = tf2::toMsg(q);

  t.transform.translation.x = 0.0;
  t.transform.translation.y = 0.0;
  t.transform.translation.z = -0.1765;
  tf2_broadcaster_->sendTransform(t);
}

void InformationNode::HandleUploadCMD_10(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
  UploadCMD_10 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(10)",
      data.size(), sizeof(receive_packet));
    return;
  }
  std::copy(
    data.begin(),
    data.end(),
    reinterpret_cast<uint8_t *>(&receive_packet));

  const double dist = std::sqrt(std::pow(receive_packet.center_x, 2) + std::pow(receive_packet.center_y, 2) + std::pow(receive_packet.center_z, 2));
  if (dist < 0.5)
  {
    receive_packet.center_x = 3.0;
    receive_packet.center_y = 0.0;
    receive_packet.center_z = 0.0;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "The distance is too small: %f, may be caused by noise, ignore this packet.", dist);
    return;
  }

  receive_packet.r1 = std::clamp(receive_packet.r1, 0.0625f, 0.4f);
  receive_packet.r2 = std::clamp(receive_packet.r2, 0.0625f, 0.4f);
  receive_packet.pz = std::clamp(receive_packet.pz, -0.3f, 0.3f);

  simulation_param_client_modify_->set_parameters({
    rclcpp::Parameter("point_to_point_mode_enable", receive_packet.mode != 0),
    rclcpp::Parameter("center_x", receive_packet.center_x),
    rclcpp::Parameter("center_y", receive_packet.center_y),
    rclcpp::Parameter("z1", receive_packet.center_z),
    rclcpp::Parameter("z2", receive_packet.center_z + receive_packet.pz),
    rclcpp::Parameter("r1", receive_packet.r1),
    rclcpp::Parameter("r2", receive_packet.r2),
    rclcpp::Parameter("dtheta", receive_packet.dtheta),
    rclcpp::Parameter("move_start_x", receive_packet.point_start[0]),
    rclcpp::Parameter("move_start_y", receive_packet.point_start[1]),
    rclcpp::Parameter("move_target_x", receive_packet.point_end[0]),
    rclcpp::Parameter("move_target_y", receive_packet.point_end[1]),
    rclcpp::Parameter("move_speed_frequency", receive_packet.move_speed_frequency)
  });
  
}


void InformationNode::modifyAutoAimMode(uint8_t autoaim_mode)
{
  std::string autoaim_mode_str = autoaim_mode_map_.at(autoaim_mode);

  // Protect
  if constexpr (ROBOT_TYPE == RobotType::Hero)
  {
    if (autoaim_mode_str == "small" || autoaim_mode_str == "big")
    {
      autoaim_mode_str = "autoaim";
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "The ROBOT_TYPE is Hero, but get autoaim_mode is %s, use autoaim", autoaim_mode_str.c_str());
    }
  }

  const int reco_status = (autoaim_mode_str == "autoaim" || autoaim_mode_str == "normal") ? 1 : 0;
  // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %s", autoaim_mode.c_str());
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode_str)});

  if constexpr (ROBOT_TYPE != RobotType::Hero && ROBOT_TYPE != RobotType::AirRobot)
  {
    rune_pre_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode_str)});
    rune_openvino_param_client_modify_->set_parameters(
      {rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1),
      rclcpp::Parameter("autoaim_mode", autoaim_mode_str)});
    rune_openvino_param_client_modify_->set_parameters({
      rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1)});
  }

  reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("NodeStatus", reco_status)});

  const double autoaim_expo = this->get_parameter("autoaim_expo").as_double();
  const double autoaim_gain = this->get_parameter("autoaim_gain").as_double();
  const double rune_expo = this->get_parameter("rune_expo").as_double();
  const double rune_gain = this->get_parameter("rune_gain").as_double();
  camera_param_client_modify_->set_parameters({
    rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo : rune_expo),
    rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain : rune_gain)});
}

void InformationNode::modifyMyTeamColor(uint8_t my_team_color)
{
  // Change Fire Control Params
  rclcpp::Parameter param{};
  if (my_team_color == RED_TEAM)
  {
    param = rclcpp::Parameter("lightbar_color", "Blue");
  }
  else if (my_team_color == BLUE_TEAM)
  {
    param = rclcpp::Parameter("lightbar_color", "Red");
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown team color: %x", my_team_color);
    return;
  }

  reco_param_client_modify_->set_parameters({param});

  if constexpr (ROBOT_TYPE != RobotType::Hero && ROBOT_TYPE != RobotType::AirRobot)
  {
    rune_openvino_param_client_modify_->set_parameters({param});
  }


  if constexpr (ROBOT_TYPE == RobotType::Sentry)
  {
    if (back_reco_param_client_modify_ || left_reco_param_client_modify_ || right_reco_param_client_modify_)
    {
      back_reco_param_client_modify_->set_parameters({param});
      left_reco_param_client_modify_->set_parameters({param});
      right_reco_param_client_modify_->set_parameters({param});
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "One or more of the Sentry Feel Reco Param Client Modifys is nullptr");
    }
  }
}
void InformationNode::modifyParameters(uint8_t AllowToAttackOutpost,uint8_t AllowToAttackEngineer)
{
  // Change Fire Control Params
  using namespace std::chrono_literals;
  
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("allow_attack_engineer", static_cast<bool>(AllowToAttackEngineer))});
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("allow_attack_outpost", static_cast<bool>(AllowToAttackOutpost))});
}
} // namespace rm