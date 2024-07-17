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
    imu_msg.header.stamp =
      receive_stamp -
      rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1e-3);

    tf2::Quaternion q(
      receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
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

void InformationNode::HandleUploadCMD_3([[maybe_unused]]const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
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
  
  modifyParameters(receive_packet.my_team);
}

void InformationNode::HandleUploadCMD_4([[maybe_unused]]const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data)
{
  UploadCMD_4 receive_packet;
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
  
  modifyParameters(receive_packet.autoaim_mode, receive_packet.my_team,receive_packet.AllowToAttackOutpost,receive_packet.AllowToAttackEngineer);
  std::bitset<8> InvincibleState(receive_packet.InvincibleTarget);
  if(InvincibleState[0])
  {
    autoaim_sys_interfaces::msg::InvincibleState invincible_msg;
    invincible_msg.header.stamp = this->now();
    for(size_t i = 1; i < 7 ; i++)
    {
        invincible_msg.is_invincible[i-1] = InvincibleState[i];
    }
    pub_invincible_state_->publish(invincible_msg);
  }
}

void InformationNode::modifyAutoAimMode(uint8_t autoaim_mode)
{
  const std::string autoaim_mode_str = autoaim_mode_map_.at(autoaim_mode);
  const int reco_status = (autoaim_mode_str == "autoaim" || autoaim_mode_str == "normal") ? 1 : 0;
  // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %s", autoaim_mode.c_str());
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode_str)});
  rune_pre_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode_str)});
  reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("NodeStatus", reco_status)});
  rune_reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1)});

  const double autoaim_expo = this->get_parameter("autoaim_expo").as_double();
  const double autoaim_gain = this->get_parameter("autoaim_gain").as_double();
  const double rune_expo = this->get_parameter("rune_expo").as_double();
  const double rune_gain = this->get_parameter("rune_gain").as_double();
  camera_param_client_modify_->set_parameters({
    rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo : rune_expo),
    rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain : rune_gain)});
}

void InformationNode::modifyParameters(uint8_t my_team)
{
  // Change Fire Control Params
  if (my_team == RED_TEAM)
  {
    reco_param_client_modify_->set_parameters({
      rclcpp::Parameter("lightbar_color", "Blue")});
    rune_reco_param_client_modify_->set_parameters({
      rclcpp::Parameter("lightbar_color", "Blue")});
  }
  else if (my_team == BLUE_TEAM)
  {
    reco_param_client_modify_->set_parameters({
      rclcpp::Parameter("lightbar_color", "Red")});
    rune_reco_param_client_modify_->set_parameters({
      rclcpp::Parameter("lightbar_color", "Red")});
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown team color: %x", my_team);
  }
}
void InformationNode::modifyParameters(uint8_t autoaim_status, uint8_t my_team ,uint8_t AllowToAttackOutpost,uint8_t AllowToAttackEngineer)
{
  // Change Fire Control Params
  const std::string autoaim_mode = autoaim_mode_map_.at(autoaim_status);
  const auto lightbar_color = my_team == RED_TEAM ? "Blue" : "Red";
  const int reco_status = (autoaim_mode == "autoaim" || autoaim_mode == "normal") ? 1 : 0;
  // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %s", autoaim_mode.c_str());
  using namespace std::chrono_literals;
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode)});
  
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("allow_attack_engineer", static_cast<bool>(AllowToAttackEngineer))});
  fc_param_client_modify_->set_parameters({rclcpp::Parameter("allow_attack_outpost", static_cast<bool>(AllowToAttackOutpost))});
  // rune_pre_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode)});
  reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("lightbar_color", lightbar_color),
    rclcpp::Parameter("NodeStatus", reco_status)});
  rune_reco_param_client_modify_->set_parameters({
    rclcpp::Parameter("lightbar_color", lightbar_color),
    rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1)});

  const double autoaim_expo = this->get_parameter("autoaim_expo").as_double();
  const double autoaim_gain = this->get_parameter("autoaim_gain").as_double();
  const double rune_expo = this->get_parameter("rune_expo").as_double();
  const double rune_gain = this->get_parameter("rune_gain").as_double();
  camera_param_client_modify_->set_parameters({
    rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo : rune_expo),
    rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain : rune_gain)});
}
} // namespace rm