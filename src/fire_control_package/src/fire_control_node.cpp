#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Fire Control Node start...");

  rclcpp::SubscriptionOptions send_serial_options;
  send_serial_options.callback_group = send_serial_group_;
  sub_tracker_units_ = this->create_subscription<autoaim_sys_interfaces::msg::Units>(
    "/tracker/units", rclcpp::SensorDataQoS(),
    std::bind(&FireControlNode::unitsCallback, this, std::placeholders::_1), send_serial_options);

  rclcpp::PublisherOptions send_options;
  send_options.callback_group = send_serial_group_;
  send_serial_data_ = this->create_publisher<drivers_interfaces::msg::SerialData>(
    "/driver/serial/send", 10, send_options);

  rclcpp::SubscriptionOptions receive_options;
  receive_options.callback_group = receive_serial_group_;
  receive_serial_data_ = this->create_subscription<drivers_interfaces::msg::SerialData>(
    "/driver/serial/receive", rclcpp::SensorDataQoS(),
    std::bind(&FireControlNode::receiveCallback, this, std::placeholders::_1), receive_options);
  //  using std::chrono::operator""ms;
  //  timer_ = this->create_wall_timer(
  //      10ms, std::bind(&FireControlNode::controlGimbal, this)
  //    );

  debug_dt_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/serial_dt", rclcpp::SensorDataQoS());

  pub_debug_yaw_ = this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/yaw", 10);
  pub_debug_pitch_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/pitch", 10);

  // TF2
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf2_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = rclcpp::Time(0);
    t.header.frame_id = "gimbal_frame";
    t.child_frame_id = "camera_frame";
    t.transform.translation.x = 0.1;
    t.transform.translation.y = 0.0;
    t.transform.translation.z = 0.053;
    t.transform.rotation.x = 0;
    t.transform.rotation.y = 0;
    t.transform.rotation.z = 0;
    t.transform.rotation.w = 1;
    tf2_static_broadcaster_->sendTransform(t);
  }
}

void FireControlNode::unitsCallback(
  const autoaim_sys_interfaces::msg::Units::ConstSharedPtr & units)
{
  if (units->units.empty()) return;

  autoaim_sys_interfaces::msg::Unit aim_unit;
  std::string autoaim_mode = this->get_parameter("autoaim_mode").as_string();
   if (autoaim_mode == "normal")
   {
     id_lock = "None";
     return;
   }
  if (id_lock == "None")
  {
    autoaim_sys_interfaces::msg::Unit min_unit;
    double target_distance = INFINITY;
    for (auto& unit : units->units)
    {
      double dist = getGimbalDist(unit);
      if (dist < target_distance)
      {
        min_unit = unit;
        target_distance = dist;
      }
    }
    aim_unit = min_unit;
    // RCLCPP_INFO(this->get_logger(), "Armor Label: %s, distance: %lf", aim_unit.armor.label.c_str(), target_distance);
    id_lock = aim_unit.armor.label;
    id_lock_stamp = this->now();
  }
  else
  {
    bool is_find = false;
    for (auto& unit : units->units)
    {
      if (unit.armor.label == id_lock && unit.is_track == 1)
      {
        aim_unit = unit;
        id_lock_stamp = this->now();
        is_find = true;
        break;
      }
    }
    if ((this->now() - id_lock_stamp).seconds() > 1.0)
    {
      RCLCPP_INFO(this->get_logger(), "Lost Target.");
      id_lock = "None";
      id_lock_stamp = this->now();
    }
    if (!is_find) return;
  }
  if (!aim_unit.is_track)
  {
    RCLCPP_INFO(this->get_logger(), "Lock unit isn't track");
    return;
  }

  const double dt = (this->now() - aim_unit.header.stamp).seconds();
  auto s = aim_unit.armor.target_state;
  s.x += s.dx * dt;
  s.y += s.dy * dt;
  s.z += s.dz * dt;

//  const double pitch = std::atan2(s.z, std::sqrt(s.x*s.x + s.y*s.y));
//  const double yaw = std::atan2(s.y, s.x);
  double pitch;
  double yaw;
  bullet_solve_->query({s.x, s.y, s.z}, {s.dx, s.dy, s.dz}, yaw, pitch);

  std_msgs::msg::Float64 yaw_msg;
  yaw_msg.data = yaw / M_PI * 180.0;
  std_msgs::msg::Float64 pitch_msg;
  pitch_msg.data = pitch / M_PI * 180.0;

  pub_debug_yaw_->publish(yaw_msg);
  pub_debug_pitch_->publish(pitch_msg);

  DownloadCMD_1 packet;
  packet.TgtStatus = 1;
  packet.Yaw = static_cast<float>(yaw);
  packet.Pitch = static_cast<float>(pitch);
  std::vector<uint8_t> send_buf(sizeof(packet));
  drivers_interfaces::msg::SerialData data;
  data.cmd = 1;
  data.data.resize(sizeof(packet));
  std::copy(
    reinterpret_cast<uint8_t *>(&packet), reinterpret_cast<uint8_t *>(&packet) + sizeof(packet),
    data.data.begin());
  send_serial_data_->publish(data);
}

void FireControlNode::receiveCallback(
  const drivers_interfaces::msg::SerialData::ConstSharedPtr & serial_data)
{
  if (serial_data->data.empty()) return;

  if (serial_data->cmd == 1)
  {
    UploadCMD_1 receive_packet;
    if (serial_data->data.size() != sizeof(receive_packet))
    {
      RCLCPP_ERROR(
        this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(1)",
        serial_data->data.size(), sizeof(receive_packet));
      return;
    }
    std::copy(
      serial_data->data.begin(), serial_data->data.end(),
      reinterpret_cast<uint8_t *>(&receive_packet));

    // TF2 Publish
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = (rclcpp::Time)serial_data->header.stamp -
                     rclcpp::Duration::from_nanoseconds(receive_packet.INSTimeCost * 1000000);
    t.header.frame_id = "odom_frame";
    t.child_frame_id = "gimbal_frame";
    tf2::Quaternion q(
      receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
    q.normalize();
    t.transform.rotation = tf2::toMsg(q);
    tf_broadcaster_->sendTransform(t);

    std_msgs::msg::Float64 dt;
    dt.data = receive_packet.INSTimeCost;
    debug_dt_->publish(dt);
  }
  else if (serial_data->cmd == 2)
  {
    UploadCMD_2 receive_packet;
    if (serial_data->data.size() != sizeof(receive_packet))
    {
      RCLCPP_ERROR(
        this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(1)",
        serial_data->data.size(), sizeof(receive_packet));
      return;
    }
    std::copy(
      serial_data->data.begin(), serial_data->data.end(),
      reinterpret_cast<uint8_t *>(&receive_packet));

    {
      // TF2 Publish
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = (rclcpp::Time)serial_data->header.stamp -
                       rclcpp::Duration::from_nanoseconds(receive_packet.INSTimeCost * 1000000);
      t.header.frame_id = "odom_frame";
      t.child_frame_id = "gimbal_frame";
      tf2::Quaternion q(
        receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
      q.normalize();
      t.transform.rotation = tf2::toMsg(q);
      tf_broadcaster_->sendTransform(t);

      std_msgs::msg::Float64 dt;
      dt.data = receive_packet.INSTimeCost;
      debug_dt_->publish(dt);
    }

    {
      pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu_stm32", rclcpp::SensorDataQoS());

      sensor_msgs::msg::Imu imu_msg;

      std_msgs::msg::Float64 _dt;
      _dt.data = receive_packet.INSTimeCost;
      debug_dt_->publish(_dt);

      imu_msg.header.frame_id = "IMU";
      imu_msg.header.stamp = (rclcpp::Time)serial_data->header.stamp -
                             rclcpp::Duration::from_nanoseconds(receive_packet.INSTimeCost * 1000000);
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
  }
}

}  // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::FireControlNode)
