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
  tf2::Quaternion q(
    receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
  //      pub_imu_->publish(imu_msg);
  q.normalize();
  t.transform.rotation = tf2::toMsg(q);
  tf2_broadcaster_->sendTransform(t);

  std_msgs::msg::Float64 dt;
  dt.data = receive_packet.INSTimeCost;
  debug_dt_->publish(dt);

#if !USE_DOUBLE_PACKET_HANDLE
  // Change Fire Control Params
  const std::string autoaim_mode = autoaim_mode_map_.at(receive_packet.autoaim_status);
  // const bool enemy_sentry_invincible = receive_packet.IsEnemySentryInvincible == 1U ? true : false;
  // const bool allow_attack_outpost = receive_packet.AllowToAttackOutpost == 1U ? true : false;
  // RCLCPP_INFO(this->get_logger(), "IsEnemySentryInvincible: %d", enemy_sentry_invincible);
  if (autoaim_mode != autoaim_status_last)
  {
    const auto lightbar_color = receive_packet.my_team == RED_TEAM ? "Blue" : "Red";
    setRecoColorAsync(rclcpp::Parameter("lightbar_color", lightbar_color));
    setRuneRecoColorAsync(rclcpp::Parameter("lightbar_color", lightbar_color));
    setFCParamAsync(rclcpp::Parameter("autoaim_mode", autoaim_mode));
    setRuneFCParamAsync(rclcpp::Parameter("autoaim_mode", autoaim_mode));
    const int reco_status = (autoaim_mode == "autoaim" || autoaim_mode == "normal") ? 1 : 0;
    if (reco_status != reco_status_last)
    {
      setRecoStatusAsync(rclcpp::Parameter("NodeStatus", reco_status));
      setRuneRecoStatusAsync(rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1));
      autoaim_expo_ = this->get_parameter("autoaim_expo").as_double();
      autoaim_gain_ = this->get_parameter("autoaim_gain").as_double();
      rune_hometest_expo_ = this->get_parameter("rune_hometest_expo").as_double();
      rune_hometest_gain_ = this->get_parameter("rune_hometest_gain").as_double();
      rune_competition_expo_ = this->get_parameter("rune_competition_expo").as_double();
      rune_competition_gain_ = this->get_parameter("rune_competition_gain").as_double();
#if RuneCompetitionMode
        setCameraExpoParamAsync(
          rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo_ : rune_competition_expo_));
        setCameraGainParamAsync(rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain_ : rune_competition_gain_));
#else
        setCameraExpoParamAsync(
          rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo_ : rune_hometest_expo_));
        setCameraGainParamAsync(rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain_ : rune_hometest_gain_));
#endif
      reco_status_last = reco_status;
    }
    autoaim_status_last = autoaim_mode;
  }

  // if (enemy_sentry_invincible != sentry_invincible_last)
  // {
  //   setFCSentryParamAsync(rclcpp::Parameter("enemy_sentry_invincible", enemy_sentry_invincible));
  //   sentry_invincible_last = enemy_sentry_invincible;
  // }

  // if (allow_attack_outpost_last != allow_attack_outpost)
  // {
  //   setFCOutpostParamAsync(rclcpp::Parameter("allow_attack_outpost", allow_attack_outpost));
  //   allow_attack_outpost_last = allow_attack_outpost;
  // }

  // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %d", receive_packet.autoaim_status);
#endif
}

void InformationNode::HandleUploadCMD_2([[maybe_unused]]const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
#if USE_DOUBLE_PACKET_HANDLE
  UploadCMD_2 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(2)",
      data.size(), sizeof(receive_packet));
    return;
  }
  std::copy(
    data.begin(),
    data.end(),
    reinterpret_cast<uint8_t *>(&receive_packet));
  
  // Change Fire Control Params
  const std::string autoaim_mode = autoaim_mode_map_.at(receive_packet.autoaim_status);
  // const bool enemy_sentry_invincible = receive_packet.IsEnemySentryInvincible == 1U ? true : false;
  // const bool allow_attack_outpost = receive_packet.AllowToAttackOutpost == 1U ? true : false;
  // RCLCPP_INFO(this->get_logger(), "IsEnemySentryInvincible: %d", enemy_sentry_invincible);
  if (autoaim_mode != autoaim_status_last)
  {
    const auto lightbar_color = receive_packet.my_team == RED_TEAM ? "Blue" : "Red";
    setRecoColorAsync(rclcpp::Parameter("lightbar_color", lightbar_color));
    setRuneRecoColorAsync(rclcpp::Parameter("lightbar_color", lightbar_color));
    setFCParamAsync(rclcpp::Parameter("autoaim_mode", autoaim_mode));
    setRuneFCParamAsync(rclcpp::Parameter("autoaim_mode", autoaim_mode));
    const int reco_status = (autoaim_mode == "autoaim" || autoaim_mode == "normal") ? 1 : 0;
    if (reco_status != reco_status_last)
    {
      setRecoStatusAsync(rclcpp::Parameter("NodeStatus", reco_status));
      setRuneRecoStatusAsync(rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1));
      autoaim_expo_ = this->get_parameter("autoaim_expo").as_double();
      autoaim_gain_ = this->get_parameter("autoaim_gain").as_double();
      rune_hometest_expo_ = this->get_parameter("rune_hometest_expo").as_double();
      rune_hometest_gain_ = this->get_parameter("rune_hometest_gain").as_double();
      rune_competition_expo_ = this->get_parameter("rune_competition_expo").as_double();
      rune_competition_gain_ = this->get_parameter("rune_competition_gain").as_double();
#if RuneCompetitionMode
        setCameraExpoParamAsync(
          rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo_ : rune_competition_expo_));
        setCameraGainParamAsync(rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain_ : rune_competition_gain_));
#else
        setCameraExpoParamAsync(
          rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo_ : rune_hometest_expo_));
        setCameraGainParamAsync(rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain_ : rune_hometest_gain_));
#endif
      reco_status_last = reco_status;
    }
    autoaim_status_last = autoaim_mode;
  }

  // if (enemy_sentry_invincible != sentry_invincible_last)
  // {
  //   setFCSentryParamAsync(rclcpp::Parameter("enemy_sentry_invincible", enemy_sentry_invincible));
  //   sentry_invincible_last = enemy_sentry_invincible;
  // }

  // if (allow_attack_outpost_last != allow_attack_outpost)
  // {
  //   setFCOutpostParamAsync(rclcpp::Parameter("allow_attack_outpost", allow_attack_outpost));
  //   allow_attack_outpost_last = allow_attack_outpost;
  // }

  // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %d", receive_packet.autoaim_status);
#else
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
    - rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1.0e-3);
    t.header.frame_id = "odom_frame";
    t.child_frame_id = "gimbal_frame";
    tf2::Quaternion q(
      receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
    q.normalize();
    t.transform.rotation = tf2::toMsg(q);
    tf2_broadcaster_->sendTransform(t);

    std_msgs::msg::Float64 dt;
    dt.data = receive_packet.INSTimeCost;
    debug_dt_->publish(dt);
  }

  {
    sensor_msgs::msg::Imu imu_msg;

    std_msgs::msg::Float64 _dt;
    _dt.data = receive_packet.INSTimeCost;
    debug_dt_->publish(_dt);

    imu_msg.header.frame_id = "IMU";
    imu_msg.header.stamp = receive_stamp -
      rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1e-3);
    tf2::Quaternion q(
      receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, -receive_packet.q_w);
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
#endif
}

void InformationNode::HandleUploadCMD_3(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
#if USE_DOUBLE_PACKET_HANDLE
  UploadCMD_3 receive_packet;
  if (data.size() != sizeof(receive_packet))
  {
    RCLCPP_ERROR(
      this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(3)",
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
    - rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1.0e-3);
    t.header.frame_id = "odom_frame";
    t.child_frame_id = "gimbal_frame";
    tf2::Quaternion q(
      receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
    q.normalize();
    t.transform.rotation = tf2::toMsg(q);
    tf2_broadcaster_->sendTransform(t);

    std_msgs::msg::Float64 dt;
    dt.data = receive_packet.INSTimeCost;
    debug_dt_->publish(dt);
  }

  {
    sensor_msgs::msg::Imu imu_msg;

    std_msgs::msg::Float64 _dt;
    _dt.data = receive_packet.INSTimeCost;
    debug_dt_->publish(_dt);

    imu_msg.header.frame_id = "IMU";
    imu_msg.header.stamp = receive_stamp -
      rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1e-3);
    tf2::Quaternion q(
      receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, -receive_packet.q_w);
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
#else
  RCL_UNUSED(receive_stamp);
  RCL_UNUSED(data);
#endif
}
} // namespace rm