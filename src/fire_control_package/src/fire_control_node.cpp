#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Fire Control Node start...");

  aim_tracked_unit_ = std::make_shared<autoaim_sys_interfaces::msg::TrackedUnit>();

  sub_tracker_units_ = this->create_subscription<autoaim_sys_interfaces::msg::TrackedUnits>(
    "/tracker/cv_model/odom_tracked_units", rclcpp::SensorDataQoS(),
    std::bind(&FireControlNode::tracked_unitsCallback, this, std::placeholders::_1));

  using namespace std::chrono_literals;
  control_gimbal_timer_ = this->create_wall_timer(
    1ms, std::bind(&FireControlNode::controlGimbalCallback, this));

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
  this->declare_parameter<double>("bullet_speed", 27.8);

  // center_x = this->declare_parameter<double>("center_x");
  // center_y = this->declare_parameter<double>("center_y");
  // center_z = this->declare_parameter<double>("center_z");
  // r1 = this->declare_parameter<double>("r1");
  // r2 = this->declare_parameter<double>("r2");
  // theta = this->declare_parameter<double>("theta");
  // dtheta = this->declare_parameter<double>("dtheta");
}

void FireControlNode::controlGimbalCallback()
{
  DownloadCMD_1 packet;
  const double dt = (this->now() - aim_tracked_unit_->header.stamp).seconds();

  if (dt > 1)
  {
    packet.target_status = 0;
    packet.health_check = 1;
    std::vector<uint8_t> send_buf(sizeof(packet));
    drivers_interfaces::msg::SerialData data;
    data.cmd = 1;
    data.data.resize(sizeof(packet));
    std::copy(
      reinterpret_cast<uint8_t *>(&packet), reinterpret_cast<uint8_t *>(&packet) + sizeof(packet),
      data.data.begin());
    send_serial_data_->publish(data);
    return; 
  }
  
  
  auto s = aim_tracked_unit_->tracked_armor.target_state;
  s.x += s.dx * dt;
  s.y += s.dy * dt;
  s.z += s.dz * dt;

  // const double serial_cost = 0.8 * 1e-3;
  const double shoot_cost = 0;

  // s.x += s.dx * (serial_cost+shoot_cost);
  // s.y += s.dy * (serial_cost+shoot_cost);
  // s.z += s.dz * (serial_cost+shoot_cost);

  double bullet_fly_time{}; 
  double bullet_speed = this->get_parameter("bullet_speed").as_double();
  double pitch = bullet_solve_->bulletCompensation(std::sqrt(s.x*s.x + s.y*s.y), s.z, 0, bullet_speed, bullet_fly_time);

  // 二次预测
  const auto pre_x = s.x + s.dx * bullet_fly_time;
  const auto pre_y = s.y + s.dy * bullet_fly_time;
  const auto pre_z = s.z + s.dz * bullet_fly_time;
  pitch = bullet_solve_->bulletCompensation(std::sqrt(pre_x*pre_x + pre_y*pre_y), pre_z, 0, bullet_speed, bullet_fly_time);
 
  pitch += deg2rad(0.2);
  // RCLCPP_INFO(this->get_logger(), "Pitch: %lf", pitch);
  // s.x += s.dx * bullet_fly_time;
  // s.y += s.dy * bullet_fly_time;
  // s.z += s.dz * bullet_fly_time;
  // RCLCPP_INFO(this->get_logger(), "Bullet fly time: %lf", bullet_fly_time);
  double yaw = std::atan2(s.y, s.x);
  yaw += deg2rad(-0.2);
  // double pitch = std::atan2(s.z, std::sqrt(s.x*s.x+s.y+s.y));

  // Protect the gimbal
  if (M_PI < yaw)  yaw -= 2*M_PI;
  if (-M_PI > yaw) yaw += 2*M_PI;

  if (M_PI < pitch)  pitch -= 2*M_PI;
  if (-M_PI > pitch) pitch += 2*M_PI;

  if (!std::isnormal(yaw) || !std::isnormal(pitch))
  {
    RCLCPP_ERROR(this->get_logger(), "yaw: %lf, pitch: %lf", yaw, pitch);
    return;
  }

  // RCLCPP_INFO(this->get_logger(), "Yaw: %lf, Pitch: %lf", yaw / M_PI * 180.0, pitch / M_PI * 180.0);

  std_msgs::msg::Float64 yaw_msg;
  yaw_msg.data = rad2deg(yaw);
  std_msgs::msg::Float64 pitch_msg;
  pitch_msg.data = rad2deg(pitch);

  pub_debug_yaw_->publish(yaw_msg);
  pub_debug_pitch_->publish(pitch_msg);

  const int shoot_freq_gain = shootEvaluate(
    // std::abs(getGimbalForwardDist(*aim_tracked_unit_)),
    std::abs(s.x),
    bullet_fly_time,
    {0.0, pitch, yaw},
    aim_tracked_unit_->tracked_armor.size == "Small" ? ArmorSize::SMALL : ArmorSize::BIG);
  packet.allow_shoot = shoot_freq_gain > 0 ? 1 : 0;
  packet.shoot_frequency = ShootFrequency::BASE_SHOOT_FREQ + shoot_freq_gain;
  // RCLCPP_INFO(this->get_logger(), "Allow shoot %d", packet.shoot_frequency);
  packet.yaw = static_cast<float>(yaw);
  packet.pitch = static_cast<float>(pitch);
  packet.health_check = 1;
  packet.target_status = 1;
   
  std::vector<uint8_t> send_buf(sizeof(packet));
  drivers_interfaces::msg::SerialData data;
  data.cmd = 1;
  data.data.resize(sizeof(packet));
  std::copy(
    reinterpret_cast<uint8_t *>(&packet), reinterpret_cast<uint8_t *>(&packet) + sizeof(packet),
    data.data.begin());
  send_serial_data_->publish(data);
}

void FireControlNode::tracked_unitsCallback(
  const autoaim_sys_interfaces::msg::TrackedUnits::ConstSharedPtr & tracked_units)
{
  // RCLCPP_ERROR(this->get_logger(), "FFFFuck.");
  if (tracked_units->tracked_units.empty()) return;
  // autoaim_sys_interfaces::msg::TrackedUnit aim_tracked_unit;
  
  // RCLCPP_INFO(this->get_logger(), "Id: %d", id_lock);
  if (tracked_units->tracked_units.at(0).is_tracked)
  {
    *aim_tracked_unit_ = tracked_units->tracked_units.at(0);
    id_lock = 0;
    id_lock_stamp = this->now();
    return;
  }
  if ((this->now() - id_lock_stamp).seconds() > 1.5)
  {
    // RCLCPP_ERROR(this->get_logger(), "FFFFuck2.");
    id_lock = -1;
  }
  if (id_lock != -1)
  {
    if (0 > id_lock || id_lock > 7)
    {
      RCLCPP_ERROR(this->get_logger(), "ID Lock Out of Range.");
      id_lock = -1;
      return;
    }
    *aim_tracked_unit_ = tracked_units->tracked_units.at(id_lock);
    id_lock_stamp = this->now();
    return;
  }
  if (id_lock == -1)
  {
    autoaim_sys_interfaces::msg::TrackedUnit min_dist_unit;
    double min_dist = INFINITY;
    int min_index = -1;
    for (int i = 0; i < 7; ++i)
    {
      const auto& unit = tracked_units->tracked_units.at(i);
      if (!unit.is_tracked) continue;  

      const double forward_dist = unit.tracked_armor.target_state.x;
      if (forward_dist < min_dist)
      {
        min_dist = forward_dist;
        min_dist_unit = unit;
        min_index = i;
      }
    }

    if (min_dist > 10) return;

    *aim_tracked_unit_ = min_dist_unit;
    id_lock = min_index;
    id_lock_stamp = this->now();
  }

  // RCLCPP_INFO(this->get_logger(), "Armor: %s", aim_tracked_unit_->tracked_armor.label.c_str());

  // if (!aim_unit.is_track)
  // {
  //   RCLCPP_INFO(this->get_logger(), "Lock unit isn't track");
  //   return;
  // }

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
    tf2_buffer_->lookupTransform("gimbal_frame", "odom_frame", tf2::TimePointZero);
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

int FireControlNode::shootEvaluate(double armor_distance, double bullet_fly_time, const EulerAngle& shoot_euler_angle, ArmorSize armor_size)
{
  // 弹丸飞行时间过长不进行设计
  // RCLCPP_INFO(this->get_logger(), "Fly time: %lf", bullet_fly_time);
  if (bullet_fly_time > shoot_evaluation_params_.max_bullet_flight_time)
  {
    // RCLCPP_INFO(this->get_logger(), "Fuck1.");
    return 0;
  }
  // RCLCPP_INFO(this->get_logger(), "check:%lf, %lf ,%lf, %lf", armor_distance, shoot_euler_angle.roll, shoot_euler_angle.pitch, shoot_euler_angle.yaw);
  auto [gimbal_roll, gimbal_pitch, gimbal_yaw] = getGimbalEulerAngle();

  const double yaw_diff = std::abs(shoot_euler_angle.yaw - gimbal_yaw);
  const double pitch_diff = std::abs(shoot_euler_angle.pitch - gimbal_pitch);

  const double pitch_length = (125.0/2.0) / 1e3;
  const double yaw_length = (armor_size == ArmorSize::SMALL ? 135.0/2.0 : 229.0/2.0) / 1e3;
  const double pitch_range = std::atan2(pitch_length, armor_distance);
  const double yaw_range = std::atan2(yaw_length, armor_distance);
  // RCLCPP_INFO(this->get_logger(), "check1:%lf, %lf", yaw_diff, pitch_diff);
  // RCLCPP_INFO(this->get_logger(), "check2:%lf, %lf", yaw_range, pitch_range);

  // 若 yaw 轴指向误差和 pitch 轴指向误差任一大于装甲板尺寸 1.2 倍，则不进行射击
  // if (yaw_diff > yaw_range*1.2 || pitch_diff > pitch_range*1.2)
  // {
  //   // RCLCPP_INFO(this->get_logger(), "Fuck2.");
  //   return 0;
  // }

  if (yaw_diff > yaw_range*4 || pitch_diff > pitch_range*4)
  {
    // RCLCPP_INFO(this->get_logger(), "Fuck2.");
    return 0;
  }

  // 若预测时间足够小，则认为命中率很高，若 yaw 轴指向误差小于装甲板尺寸，直接采用最高射频射击
  if (bullet_fly_time < shoot_evaluation_params_.safe_bullet_flight_time)
  {
    if (yaw_diff < yaw_range)
    {
      return ShootFrequency::MAX_SHOOT_FREQ;
    }
  }

  // 对于不远不近且 yaw 轴指向误差不大的一般目标，射频由预测时间计算得到
  // const int auto_shoot_freq_gain = MEDIUM_SHOOT_FREQ;
  // RCLCPP_INFO(
  //   this->get_logger(), "shoot yaw: %lf, gimbal yaw: %lf, diff yaw: %lf \nshoot pitch: %lf, gimbal pitch: %lf, diff pitch: %lf",
  //   rad2deg(shoot_euler_angle.yaw), rad2deg(gimbal_yaw), rad2deg(std::abs(shoot_euler_angle.yaw - gimbal_yaw)),
  //   rad2deg(shoot_euler_angle.pitch), rad2deg(gimbal_pitch), rad2deg(std::abs(shoot_euler_angle.pitch - gimbal_pitch)));
  return MEDIUM_SHOOT_FREQ;
}

double FireControlNode::getGimbalDist(const autoaim_sys_interfaces::msg::TrackedUnit& tracked_unit)
{
  geometry_msgs::msg::PoseStamped odom_frame_pose;
  geometry_msgs::msg::PoseStamped gimbal_frame_pose;
  gimbal_frame_pose.header.stamp = tracked_unit.header.stamp;
  gimbal_frame_pose.header.frame_id = "gimbal_frame";
  odom_frame_pose.pose.position.x = tracked_unit.tracked_armor.target_state.x;
  odom_frame_pose.pose.position.y = tracked_unit.tracked_armor.target_state.y;
  odom_frame_pose.pose.position.z = tracked_unit.tracked_armor.target_state.z;
  odom_frame_pose.header.stamp = tracked_unit.header.stamp;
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
  RCLCPP_INFO(this->get_logger(), "Armor: %s, Dist: %lf", tracked_unit.tracked_armor.label.c_str(), dist);
  return dist;
}

double FireControlNode::getGimbalForwardDist(const autoaim_sys_interfaces::msg::TrackedUnit& tracked_unit)
{
  geometry_msgs::msg::PoseStamped odom_frame_pose;
  geometry_msgs::msg::PoseStamped gimbal_frame_pose;
  gimbal_frame_pose.header.stamp = tracked_unit.header.stamp;
  gimbal_frame_pose.header.frame_id = "gimbal_frame";
  odom_frame_pose.pose.position.x = tracked_unit.tracked_armor.target_state.x;
  odom_frame_pose.pose.position.y = tracked_unit.tracked_armor.target_state.y;
  odom_frame_pose.pose.position.z = tracked_unit.tracked_armor.target_state.z;
  odom_frame_pose.header.stamp = tracked_unit.header.stamp;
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

  return gimbal_frame_pose.pose.position.x;
}

}  // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::FireControlNode)
