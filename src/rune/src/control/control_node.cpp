#include "control/control_node.hpp"

namespace rune
{

ControlNode::ControlNode(const rclcpp::NodeOptions & options) : rclcpp::Node("ControlNode", options)
{
  RCLCPP_INFO(this->get_logger(), "Rune-ControlNode start ...");

  yaw_compensation_   = this->declare_parameter<double>("yaw_compensation", 0);
  pitch_compensation_ = this->declare_parameter<double>("pitch_compensation", 0);
  buttle_speed_       = this->declare_parameter<double>("buttle_speed", 0);
  shoot_frequency_    = this->declare_parameter<int>("shoot_frequency", 0);
  keep_track_time_    = this->declare_parameter<double>("keep_track_time", 0);

  send_serial_data_ = this->create_publisher<drivers_interfaces::msg::SerialData>(
    send_serial_topic_name_, rclcpp::SensorDataQoS());
  sub_target_ = this->create_subscription<rune_sys_interfaces::msg::Target>(
    sub_target_topic_name_,
    rclcpp::SensorDataQoS(),
    std::bind(&ControlNode::targetCallback, this, std::placeholders::_1));

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_buffer_->setUsingDedicatedThread(true);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  using std::chrono_literals::operator""ms;
  gimbal_timer_ = this->create_wall_timer(10ms, std::bind(&ControlNode::controlGimbal, this));
  params_timer_ = this->create_wall_timer(500ms, std::bind(&ControlNode::updateParams, this));

  /* debug pub */
  pub_debug_yaw_   = this->create_publisher<std_msgs::msg::Float64>(pub_debug_yaw_topic_name_,
                                                                  rclcpp::SensorDataQoS());
  pub_debug_pitch_ = this->create_publisher<std_msgs::msg::Float64>(pub_debug_pitch_topic_name_,
                                                                    rclcpp::SensorDataQoS());
  pub_debug_odom_target_ = this->create_publisher<rune_sys_interfaces::msg::Target>(
    pub_debug_odom_target_name_, rclcpp::SensorDataQoS());
}

ControlNode::~ControlNode() { RCLCPP_WARN(this->get_logger(), "Rune-ControlNode ended ..."); }

void ControlNode::targetCallback(
  const rune_sys_interfaces::msg::Target::ConstSharedPtr & target_msg)
{
  target_state_.header.stamp = target_msg->header.stamp;
  target_state_.header.frame_id = "camera_frame";
  target_state_.pose = target_msg->pose;
  target_state_.is_tracked = target_msg->is_tracked;
}

void ControlNode::controlGimbal()
{
  updateState();

  if(!target_state_.is_tracked)
  {
    return;
  }
  
  /* transform */
  geometry_msgs::msg::PoseStamped camera_frame_pose;
  geometry_msgs::msg::PoseStamped odom_frame_pose;
  camera_frame_pose.header.stamp  = target_state_.header.stamp;
  camera_frame_pose.header        = target_state_.header;
  camera_frame_pose.pose          = target_state_.pose;
  odom_frame_pose.header.frame_id = "odom_frame";
  odom_frame_pose.header.stamp    = target_state_.header.stamp;

  try
  {
    tf_buffer_->transform(camera_frame_pose, odom_frame_pose, "odom_frame");
  } catch (const tf2::TransformException & e)
  {
    RCLCPP_WARN(this->get_logger(), "Rune-TFtransform Failure: %s\n", e.what());
  }

  geometry_msgs::msg::PoseStamped target_odom_frame_pose = odom_frame_pose;

  double bullet_fly_time{};
  double pitch  = bullet_solve_->bulletCompensation(
    std::sqrt(target_odom_frame_pose.pose.position.x * target_odom_frame_pose.pose.position.x +
              target_odom_frame_pose.pose.position.y * target_odom_frame_pose.pose.position.y),
    target_odom_frame_pose.pose.position.z,
    0,
    buttle_speed_,
    bullet_fly_time);
  // double pitch = std::atan2(
  //   target_odom_frame_pose.pose.position.z,
  //   std::sqrt(target_odom_frame_pose.pose.position.x * target_odom_frame_pose.pose.position.x +
  //             target_odom_frame_pose.pose.position.y * target_odom_frame_pose.pose.position.y)
  //   );
  double yaw =
    std::atan2(target_odom_frame_pose.pose.position.y, target_odom_frame_pose.pose.position.x);
  // RCLCPP_INFO(this->get_logger(), "target yaw:%lf, target pitch:%lf", yaw, pitch);

  /* debug */
  {
    std_msgs::msg::Float64 odom_yaw_msg;
    odom_yaw_msg.data = yaw / M_PI * 180.0;
    pub_debug_yaw_->publish(odom_yaw_msg);
    std_msgs::msg::Float64 odom_pitch_msg;
    odom_pitch_msg.data = pitch / M_PI * 180.0;
    pub_debug_pitch_->publish(odom_pitch_msg);
    rune_sys_interfaces::msg::Target odom_target_msg;
    odom_target_msg.header = target_state_.header;
    odom_target_msg.pose   = odom_frame_pose.pose;
    pub_debug_odom_target_->publish(odom_target_msg);
  }

  /* build send serial-msg */
  const double yaw_compensation   = yaw_compensation_ / 180.0 * M_PI;
  const double pitch_compensation = pitch_compensation_ / 180.0 * M_PI;
  float yaw_send      = static_cast<float>(yaw + yaw_compensation);
  float pitch_send    = static_cast<float>(pitch + pitch_compensation);

  if (M_PI < yaw_send)
  {
    yaw_send -= 2 * M_PI;
  }
  if (-M_PI > yaw_send)
  {
    yaw_send += 2 * M_PI;
  }
  if (M_PI < pitch_send)
  {
    pitch_send -= 2 * M_PI;
  }
  if (-M_PI > pitch_send)
  {
    pitch_send += 2 * M_PI;
  }

  if (!std::isnormal(yaw_send) || !std::isnormal(pitch_send))
  {
    RCLCPP_ERROR(this->get_logger(),
                 "yaw or pitch isnt normal. yaw: %lf, pitch: %lf",
                 yaw / M_PI * 180.0,
                 pitch / M_PI * 180.0);
    return;
  }

  if (!isSafe({0, pitch_send, yaw_send}))
  {
    RCLCPP_WARN(this->get_logger(),
                "Dont allow shoot, its unsafe(yaw: %lf, pitch: %lf).",
                yaw_send / M_PI * 180.0,
                pitch_send / M_PI * 180.0);
    return;
  }

  rm::DownloadCMD_1 packet;
  packet.target_status = 1;
  // packet.allow_shoot     = static_cast<uint8_t>(isAllowShoot({0, pitch, yaw}));
  packet.allow_shoot     = 0;
  packet.shoot_frequency = static_cast<uint8_t>(shoot_frequency_);
  packet.yaw             = yaw_send;
  packet.pitch           = pitch_send;
  packet.health_check    = 1;

  std::vector<uint8_t> send_buf(sizeof(packet));
  drivers_interfaces::msg::SerialData data;
  data.cmd = 1;
  data.data.resize(sizeof(packet));
  std::copy(reinterpret_cast<uint8_t *>(&packet),
            reinterpret_cast<uint8_t *>(&packet) + sizeof(packet),
            data.data.begin());
  send_serial_data_->publish(data);
}

void ControlNode::updateState()
{
  const auto now_stamp = this->now();
  if(target_state_.is_tracked && (now_stamp - target_state_.header.stamp).seconds() > keep_track_time_)
  {
    target_state_.is_tracked = false;
  }
}

void ControlNode::updateParams()
{
  yaw_compensation_   = this->get_parameter("yaw_compensation").as_double();
  pitch_compensation_ = this->get_parameter("pitch_compensation").as_double();
  buttle_speed_       = this->get_parameter("buttle_speed").as_double();
  shoot_frequency_    = this->get_parameter("shoot_frequency").as_int();
  keep_track_time_    = this->get_parameter("keep_track_time").as_double();
}

bool ControlNode::isAllowShoot(const EulerAngle & target_eulerangle)
{
  auto [gimbal_roll, gimbal_pitch, gimbal_yaw] = getGimbalEulerAngle();

  if (std::abs(target_eulerangle.yaw - gimbal_yaw) >= M_PI / 2.0 ||
      std::abs(target_eulerangle.pitch - gimbal_pitch) >= M_PI / 2.0)
  {
    RCLCPP_WARN(this->get_logger(),
                "Dont allow shoot, dif-yaw: %lf, dif-pitch: %lf",
                target_eulerangle.yaw - gimbal_yaw,
                target_eulerangle.pitch - gimbal_pitch);
    return false;
  } else
  {
    RCLCPP_INFO(this->get_logger(), "Allow shoot.");
    return true;
  }
}

bool ControlNode::isSafe(const EulerAngle & target_eulerangle)
{
  auto [gimbal_roll, gimbal_pitch, gimbal_yaw] = getGimbalEulerAngle();

  if (std::abs(target_eulerangle.yaw - gimbal_yaw) >= M_PI / 3.0 ||
      std::abs(target_eulerangle.pitch - gimbal_pitch) >= M_PI / 3.0)
  {
    RCLCPP_WARN(this->get_logger(),
                "Limit protection, unsafely. dif-yaw: %lf, dif-pitch: %lf",
                rad2deg(target_eulerangle.yaw - gimbal_yaw),
                rad2deg(target_eulerangle.pitch - gimbal_pitch));
    return false;
  } else
  {
    // RCLCPP_INFO(this->get_logger(), "Shoot safely.");
    return true;
  }
}

ControlNode::EulerAngle ControlNode::Quaterniond2EulerAngle(const Eigen::Quaterniond & q)
{
  const double roll =
    std::atan2(2.0 * (q.w() * q.x() + q.y() * q.z()), 1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y()));
  const double pitch = std::asin(2.0 * (q.w() * q.y() - q.x() * q.z()));
  const double yaw =
    -std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
  return {roll, pitch, yaw};
}

ControlNode::EulerAngle ControlNode::getGimbalEulerAngle()
{
  try
  {
    using std::chrono::operator""ms;
    const geometry_msgs::msg::TransformStamped odom2gimbal_transform =
      tf_buffer_->lookupTransform("gimbal_frame", "odom_frame", tf2::TimePointZero, 50ms);
    const Eigen::Quaterniond gimbal_quaternion(odom2gimbal_transform.transform.rotation.w,
                                               odom2gimbal_transform.transform.rotation.x,
                                               odom2gimbal_transform.transform.rotation.y,
                                               odom2gimbal_transform.transform.rotation.z);
    return Quaterniond2EulerAngle(gimbal_quaternion);
  } catch (const tf2::TransformException & ex)
  {
    RCLCPP_WARN(this->get_logger(), "Failure: %s.", ex.what());
    return {0.0, 0.0, 0.0};
  } catch (...)
  {
    RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
    return {0.0, 0.0, 0.0};
  }
}

}  // namespace rune

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rune::ControlNode)