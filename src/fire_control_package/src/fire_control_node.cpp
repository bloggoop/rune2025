#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Fire Control Node start...");

  sub_tracker_units_ = this->create_subscription<autoaim_sys_interfaces::msg::Units>(
    "/tracker/units", rclcpp::SensorDataQoS(),
    std::bind(&FireControlNode::unitsCallback, this, std::placeholders::_1));

  rclcpp::PublisherOptions send_options;
  send_options.callback_group = send_serial_group_;
  send_serial_data_ = this->create_publisher<drivers_interfaces::msg::SerialData>(
    "/driver/serial/send", 10, send_options);

  pub_debug_yaw_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/yaw", 10);
  pub_debug_pitch_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/fire_control/pitch", 10);

  // TF2
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_buffer_->setUsingDedicatedThread(true);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  tf2_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf2_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

  autoaim_mode = this->declare_parameter<std::string>("autoaim_mode", "normal");
  this->declare_parameter<double>("bullet_speed", 26.5);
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

  double bullet_fly_time{}; 
  double bullet_speed = this->get_parameter("bullet_speed").as_double();
  double pitch = bullet_solve_->bulletCompensation(std::sqrt(s.x*s.x + s.y*s.y), s.z, 0, bullet_speed, bullet_fly_time);
  pitch += deg2rad(0.7);
  // RCLCPP_INFO(this->get_logger(), "Pitch: %lf", pitch);
  s.x += s.dx * bullet_fly_time;
  s.y += s.dy * bullet_fly_time;
  s.z += s.dz * bullet_fly_time;
  // RCLCPP_INFO(this->get_logger(), "Bullet fly time: %lf", bullet_fly_time);
  double yaw = std::atan2(s.y, s.x)
  +deg2rad(0.2);
  // double pitch = std::atan2(s.z, std::sqrt(s.x*s.x+s.y+s.y));
  //  + deg2rad(0.3);

  if (180.0 < yaw)  yaw -= 360.0;
  if (-180.0 > yaw) yaw += 360.0;

  if (180.0 < pitch)  pitch -= 360.0;
  if (-180.0 > pitch) pitch += 360.0;

  if (!std::isnormal(yaw) || !std::isnormal(pitch))
  {
    RCLCPP_ERROR(this->get_logger(), "yaw: %lf, pitch: %lf", yaw, pitch);
    return;
  }

  std_msgs::msg::Float64 yaw_msg;
  yaw_msg.data = rad2deg(yaw);
  std_msgs::msg::Float64 pitch_msg;
  pitch_msg.data = rad2deg(pitch);

  pub_debug_yaw_->publish(yaw_msg);
  pub_debug_pitch_->publish(pitch_msg);

  DownloadCMD_1 packet;
  if (isAllowShoot(
    s.x,
    {0.0, pitch, yaw},
    aim_unit.armor.size == "Small" ? ArmorSize::SMALL : ArmorSize::BIG))
  {
    // RCLCPP_INFO(this->get_logger(), "Can shoot.");
    packet.allow_shoot = 1;
  }
  packet.shoot_frequency = 6;
  packet.yaw = static_cast<float>(yaw);
  packet.pitch = static_cast<float>(pitch);
  packet.health_check = 1;
  
  std::vector<uint8_t> send_buf(sizeof(packet));
  drivers_interfaces::msg::SerialData data;
  data.cmd = 1;
  data.data.resize(sizeof(packet));
  std::copy(
    reinterpret_cast<uint8_t *>(&packet), reinterpret_cast<uint8_t *>(&packet) + sizeof(packet),
    data.data.begin());
  send_serial_data_->publish(data);
}


FireControlNode::EulerAngle FireControlNode::Quaterniond2EulerAngle(const Eigen::Quaterniond& q)
{
  const double roll = std::atan2(2.0*(q.w()*q.x() + q.y()*q.z()), 1.0 - 2.0*(q.x()*q.x() + q.y()*q.y()));
  const double pitch = std::asin(2.0*(q.w()*q.y() - q.x()*q.z()));
  const double yaw = -std::atan2(2.0*(q.w()*q.z() + q.x()*q.y()), 1.0 - 2.0*(q.y()*q.y() + q.z()*q.z()));
  return {roll, pitch, yaw};
}

FireControlNode::EulerAngle FireControlNode::getGimbalEulerAngle()
{
  try
  {
    // 构造相机坐标系到惯性坐标系的旋转矩阵
    using std::chrono::operator""ms;
    const geometry_msgs::msg::TransformStamped odom2gimbal_transform =
    tf2_buffer_->lookupTransform("gimbal_frame", "odom_frame", tf2::TimePointZero, 50ms);
    const Eigen::Quaterniond gimbal_quaternion(
      odom2gimbal_transform.transform.rotation.w, odom2gimbal_transform.transform.rotation.x,
      odom2gimbal_transform.transform.rotation.y, odom2gimbal_transform.transform.rotation.z);
    return Quaterniond2EulerAngle(gimbal_quaternion);
  }
  catch (const tf2::TransformException &ex)
  {
    RCLCPP_WARN(this->get_logger(), "Failure: %s.", ex.what());
    return {0.0, 0.0, 0.0};
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
    return {0.0, 0.0, 0.0};
  }
  
}

bool FireControlNode::isAllowShoot(double armor_distance, const EulerAngle& shoot_euler_angle, ArmorSize armor_size)
{
  // RCLCPP_INFO(this->get_logger(), "check:%lf, %lf ,%lf, %lf", armor_distance, shoot_euler_angle.roll, shoot_euler_angle.pitch, shoot_euler_angle.yaw);
  const double pitch_length = (125.0/2.0) / 1e3;
  const double yaw_length = (armor_size == ArmorSize::SMALL ? 135.0/2.0 : 225.0/2.0) / 1e3;
  const double pitch_angle = std::atan2(pitch_length, armor_distance);
  const double yaw_angle = std::atan2(yaw_length, armor_distance);

  auto [gimbal_roll, gimbal_pitch, gimbal_yaw] = getGimbalEulerAngle();

  // RCLCPP_INFO(
  //   this->get_logger(), "shoot yaw: %lf, gimbal yaw: %lf, diff yaw: %lf \nshoot pitch: %lf, gimbal pitch: %lf, diff pitch: %lf",
  //   rad2deg(shoot_euler_angle.yaw), rad2deg(gimbal_yaw), rad2deg(std::abs(shoot_euler_angle.yaw - gimbal_yaw)),
  //   rad2deg(shoot_euler_angle.pitch), rad2deg(gimbal_pitch), rad2deg(std::abs(shoot_euler_angle.pitch - gimbal_pitch)));
  if (
    std::abs(shoot_euler_angle.pitch - gimbal_pitch) < pitch_angle &&
    std::abs(shoot_euler_angle.yaw - gimbal_yaw) < yaw_angle
  )
  {
    return true;
  }
  return false;
}

double FireControlNode::getGimbalDist(const autoaim_sys_interfaces::msg::Unit& unit)
{
  geometry_msgs::msg::PoseStamped odom_frame_pose;
  geometry_msgs::msg::PoseStamped gimbal_frame_pose;
  gimbal_frame_pose.header.stamp = unit.header.stamp;
  gimbal_frame_pose.header.frame_id = "";
  odom_frame_pose.pose.position.x = unit.armor.target_state.x;
  odom_frame_pose.pose.position.y = unit.armor.target_state.y;
  odom_frame_pose.pose.position.z = unit.armor.target_state.z;
  odom_frame_pose.header.stamp = unit.header.stamp;
  odom_frame_pose.header.frame_id = "odom_frame";

  Eigen::Matrix3d camera2odom_rotation;
  try
  {
    tf2_buffer_->transform(odom_frame_pose, gimbal_frame_pose, "gimbal_frame");
  }
  catch (const tf2::TransformException &ex)
  {
    RCLCPP_WARN(this->get_logger(), "Failure: %s.", ex.what());
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
  }

  const auto& p = gimbal_frame_pose.pose.position;
  const double dist = std::sqrt(p.y*p.y + p.z*p.z);
  RCLCPP_INFO(this->get_logger(), "Armor: %s, Dist: %lf", unit.armor.label.c_str(), dist);
  return dist;
}

}  // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::FireControlNode)
