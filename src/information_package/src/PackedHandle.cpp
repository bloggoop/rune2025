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
  const auto lightbar_color = receive_packet.my_team == RED_TEAM ? "Blue" : "Red";
  const int reco_status = (autoaim_mode == "autoaim" || autoaim_mode == "normal") ? 1 : 0;
  // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %s", autoaim_mode.c_str());
  using namespace std::chrono_literals;
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode)});
  reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("lightbar_color", lightbar_color),
    rclcpp::Parameter("NodeStatus", reco_status)});
  rune_reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("lightbar_color", lightbar_color),
    rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1)});
  // rune_fc_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode)});

  const double autoaim_expo = this->get_parameter("autoaim_expo").as_double();
  const double autoaim_gain = this->get_parameter("autoaim_gain").as_double();
#if RuneCompetitionMode
  const double rune_expo = this->get_parameter("rune_competition_expo").as_double();
  const double rune_gain = this->get_parameter("rune_competition_gain").as_double();
#else
  const double rune_expo = this->get_parameter("rune_hometest_expo").as_double();
  const double rune_gain = this->get_parameter("rune_hometest_gain").as_double();
#endif
  camera_param_client_modify_->set_parameters({
    rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo : rune_expo),
    rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain : rune_gain)});

  // const bool enemy_sentry_invincible = receive_packet.IsEnemySentryInvincible == 1U ? true : false;
  // const bool allow_attack_outpost = receive_packet.AllowToAttackOutpost == 1U ? true : false;
  // fc_param_client_modify_->set_parameters({
  //   rclcpp::Parameter("enemy_sentry_invincible", enemy_sentry_invincible),
  //   rclcpp::Parameter("allow_attack_outpost", allow_attack_outpost)});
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
  const auto lightbar_color = receive_packet.my_team == RED_TEAM ? "Blue" : "Red";
  const int reco_status = (autoaim_mode == "autoaim" || autoaim_mode == "normal") ? 1 : 0;
  // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %s", autoaim_mode.c_str());
  using namespace std::chrono_literals;
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode)});
  reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("lightbar_color", lightbar_color),
    rclcpp::Parameter("NodeStatus", reco_status)});
  rune_reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("lightbar_color", lightbar_color),
    rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1)});
  // rune_fc_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode)});

  const double autoaim_expo = this->get_parameter("autoaim_expo").as_double();
  const double autoaim_gain = this->get_parameter("autoaim_gain").as_double();
#if RuneCompetitionMode
  const double rune_expo = this->get_parameter("rune_competition_expo").as_double();
  const double rune_gain = this->get_parameter("rune_competition_gain").as_double();
#else
  const double rune_expo = this->get_parameter("rune_hometest_expo").as_double();
  const double rune_gain = this->get_parameter("rune_hometest_gain").as_double();
#endif
  camera_param_client_modify_->set_parameters({
    rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo : rune_expo),
    rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain : rune_gain)});

  // const bool enemy_sentry_invincible = receive_packet.IsEnemySentryInvincible == 1U ? true : false;
  // const bool allow_attack_outpost = receive_packet.AllowToAttackOutpost == 1U ? true : false;
  // fc_param_client_modify_->set_parameters({
  //   rclcpp::Parameter("enemy_sentry_invincible", enemy_sentry_invincible),
  //   rclcpp::Parameter("allow_attack_outpost", allow_attack_outpost)});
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