#include "fire_control_package/fire_control_node.hpp"


namespace rm
{
FireControlNode::FireControlNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Fire Control Node start...");

  auto sync_callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sync_options;
  sync_options.callback_group = sync_callback_group;
  sub_tracker_units_ = this->create_subscription<autoaim_sys_interfaces::msg::Units>(
    "/tracker/units",
    rclcpp::SensorDataQoS(),
    std::bind(&FireControlNode::syncStates, this, std::placeholders::_1),
    sync_options
    );


  auto send_callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::PublisherOptions send_options;
  send_options.callback_group = send_callback_group;
  pub_serial_data_ = this->create_publisher<autoaim_sys_interfaces::msg::SerialData>(
    "/fire_control/data",
    10,
    send_options
    );

  using std::chrono::operator""ms;
  timer_ = this->create_wall_timer(
      10ms, std::bind(&FireControlNode::controlGimbal, this)
    );

  pub_debug_yaw_ = this->create_publisher<std_msgs::msg::Float64>(
    "/debug/fire_control/yaw",
    10);
  pub_debug_pitch_ = this->create_publisher<std_msgs::msg::Float64>(
    "/debug/fire_control/pitch",
    10);
}


void FireControlNode::syncStates(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr & units)
{
  if (units->units.empty()) return;
  sync_mutex_.lock();
  RCLCPP_INFO(this->get_logger(), "sync lock");
  units_ = *units;
  sync_mutex_.unlock();
  RCLCPP_INFO(this->get_logger(), "sync unlock");
}

void FireControlNode::controlGimbal()
{
  sync_mutex_.lock();
  RCLCPP_INFO(this->get_logger(), "co lock");
  if (units_.units.empty())
  {
    sync_mutex_.unlock();
    RCLCPP_INFO(this->get_logger(), "co unlock");
    return;
  }
  if (units_.units.at(0).armors.empty())
  {
    sync_mutex_.unlock();
    RCLCPP_INFO(this->get_logger(), "co unlock");
    return;
  }

  autoaim_sys_interfaces::msg::Units units = units_;
  sync_mutex_.unlock();
  RCLCPP_INFO(this->get_logger(), "co unlock");
  const auto s = units.units.at(0).armors.at(0).target_state;

  const double dt = (this->now() - units.units.at(0).header.stamp).nanoseconds() / 1000000.0;
  const double x = s.x/* + s.dx * dt*/;
  const double y = s.y/* + s.dy * dt*/;
  const double z = s.z/* + s.dz * dt*/;


  double yaw = std::atan(y / x);
  double pitch = std::atan(z / x);

  std_msgs::msg::Float64 yaw_msg;
  yaw_msg.data = yaw / M_2_PI * 360.0;
  std_msgs::msg::Float64 pitch_msg;
  pitch_msg.data = pitch / M_2_PI * 360.0;

  pub_debug_yaw_->publish(yaw_msg);
  pub_debug_pitch_->publish(pitch_msg);
}

}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::FireControlNode)
