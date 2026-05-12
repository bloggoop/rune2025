#include "information_package/information_node.hpp"


namespace rm
{
InformationNode::InformationNode(const rclcpp::NodeOptions & options)
: Node("information_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Information Node start...");
  RCLCPP_WARN(this->get_logger(), "ROBOT ID is %s", getEnumValueNameString<ROBOT_TYPE>().c_str());

  RCLCPP_INFO(this->get_logger(), "Update Params...");
  declareParams();
  checkParams();
  RCLCPP_INFO(this->get_logger(), "Update Params successfull");

  rclcpp::PublisherOptions send_options;
  pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu_stm32", 10, send_options);

  rclcpp::SubscriptionOptions receive_options;
  receive_options.callback_group = receive_serial_group_;
  receive_serial_data_ = this->create_subscription<drivers_interfaces::msg::SerialData>(
    "/driver/serial/receive", rclcpp::SensorDataQoS(),
    std::bind(&InformationNode::receiveCallback, this, std::placeholders::_1), receive_options);

  // TF2
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  reco_param_client_modify_ =
    std::make_shared<AsyncParametersClientModify>(this, "recognition_package");
  fc_param_client_modify_ =
    std::make_shared<AsyncParametersClientModify>(this, "fire_control_package");
  rune_openvino_param_client_modify_ =
    std::make_shared<AsyncParametersClientModify>(this, "/rune/OpenVINO_node");
  rune_pre_param_client_modify_ =
    std::make_shared<AsyncParametersClientModify>(this, "/rune/prediction_node");
  camera_param_client_modify_ =
    std::make_shared<AsyncParametersClientModify>(this, "camera_frame");
  simulation_param_client_modify_ =
    std::make_shared<AsyncParametersClientModify>(this, "Sim");
  
  if constexpr (ROBOT_TYPE == RobotType::Sentry)
  {
    back_reco_param_client_modify_ =
      std::make_shared<AsyncParametersClientModify>(this, "/back_recognition");
    left_reco_param_client_modify_ =
      std::make_shared<AsyncParametersClientModify>(this, "/left_recognition");
    right_reco_param_client_modify_ =
      std::make_shared<AsyncParametersClientModify>(this, "/right_recognition");
  }
  
  pub_invincible_state_ = 
    this->create_publisher<autoaim_sys_interfaces::msg::InvincibleState>("/information/invincible_state", rclcpp::SensorDataQoS());
  debug_dt_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/serial_dt", rclcpp::SensorDataQoS());
  debug_speed_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/serial_dt", rclcpp::SensorDataQoS());
  debug_heat_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/serial_dt", rclcpp::SensorDataQoS());
}

void InformationNode::receiveCallback(
  const drivers_interfaces::msg::SerialData::ConstSharedPtr & serial_data)
{
  if (serial_data->data.empty()) return;
  try
  {
    (handle_packet_.at(serial_data->cmd))(serial_data->header.stamp, serial_data->data);
  }
  catch(const std::out_of_range& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Packet Handle Error: Unknown CMD: %d, %s",
      serial_data->cmd, e.what());
  }
  catch(const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Packet Handle Error: %s", e.what());
  }
}
}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::InformationNode)
