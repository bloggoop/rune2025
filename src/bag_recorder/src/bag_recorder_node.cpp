#include "bag_recorder/bag_recorder_node.hpp"

namespace rm
{
BagRecorder::BagRecorder(const rclcpp::NodeOptions & options)
: Node("bag_recorder", options)
{
  RCLCPP_INFO(this->get_logger(), "Bag Recorder node start...");
  RCLCPP_INFO(this->get_logger(), "Create rosbag save Directory...");
  try
  {
    if (!std::filesystem::exists(rosbag_save_source_path_))
    {
      RCLCPP_WARN(this->get_logger(), "Rosbag Save Source Directory is not exists, creating...");
      std::filesystem::create_directories(rosbag_save_source_path_);
      RCLCPP_WARN(this->get_logger(), "Rosbag Save Source Directory created: %s", rosbag_save_source_path_.c_str());
    }
  }
  catch(const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Create rosbag save Directory Fail: %s", e.what());
    rosbag_save_path_ = "";
  }

  try
  {
    if (!std::filesystem::exists(rosbag_save_path_))
    {
      rosbag_save_path_ = rosbag_save_source_path_ + getNowDateStr() + "/";
      RCLCPP_WARN(this->get_logger(), "Creating Rosbag Save Directory");
      std::filesystem::create_directories(rosbag_save_path_);
      RCLCPP_WARN(this->get_logger(), "Rosbag Save Directory created: %s", rosbag_save_path_.c_str());
    }
  }
  catch(const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Create rosbag save Directory Fail: %s", e.what());
    rosbag_save_path_ = rosbag_save_source_path_;
  }
  RCLCPP_INFO(this->get_logger(), "Create rosbag save Directory successfully");

  rosbag_writer_ = std::make_unique<rosbag2_cpp::Writer>();
  refreshRosbagWriter();

  using namespace std::chrono_literals;
  timer_ = this->create_wall_timer(
    300s,
    std::bind(&BagRecorder::refreshRosbagWriter, this));
  
  addSubscription(
    subscriptions_,
    create_sub<rcl_interfaces::msg::ParameterEvent>(              "/parameter_events",                                  10),
    create_sub<tf2_msgs::msg::TFMessage>(                         "/tf",                                                10),
    create_sub<tf2_msgs::msg::TFMessage>(                         "/tf_static",                                         10),
    create_sub<autoaim_sys_interfaces::msg::Units>(               "/autoaim/camera/units",                              10),
    create_sub<autoaim_sys_interfaces::msg::Units>(               "/autoaim/odom/units",                                10),
    create_sub<geometry_msgs::msg::TransformStamped>(             "/autoaim/transform/camera2odom",                     10),
    create_sub<autoaim_sys_interfaces::msg::TrackedUnits>(        "/tracker/cv_model/odom_tracked_units",               10),
    create_sub<autoaim_sys_interfaces::msg::TrackedSpinningUnits>("/tracker/normal_spinning_model/odom_tracked_units",  10),
    create_sub<autoaim_sys_interfaces::msg::TrackedSpinningUnits>("/tracker/balance_spinning_model/odom_tracked_units", 10),
    create_sub<autoaim_sys_interfaces::msg::TrackedSpinningUnits>("/tracker/outpost_spinning_model/odom_tracked_units", 10));

}
}  // namespace rm


#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::BagRecorder)