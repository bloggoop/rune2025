#include "tracker/tracker_node.hpp"

namespace rune
{

TrackerNode::TrackerNode(const rclcpp::NodeOptions &options) : 
Node("TrackerNode", options)
{
  RCLCPP_INFO(get_logger(), "Rune TrackerNode Start...");

  declareParams();

  camera_target_sub_.subscribe(this, sub_camera_target_topic_);
  camera2odom_sub_.subscribe(this, sub_camera2odom_topic_);
  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), camera_target_sub_, camera2odom_sub_);
  sync_->registerCallback(&TrackerNode::TargetCallback, this);

  pub_tracked_target_ = this->create_publisher<autoaim_sys_interfaces::msg::TrackedRune>(pub_odom_tracker_target_, 10);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_buffer_->setUsingDedicatedThread(true);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  using std::chrono_literals::operator""ms;
  update_params_timer_ = this->create_wall_timer(500ms, std::bind(&TrackerNode::updateParams, this));
}

TrackerNode::~TrackerNode()
{
  RCLCPP_INFO(this->get_logger(), "Rune TrackerNode Shutdown...");
}

void TrackerNode::TargetCallback(const TargetMsg::ConstSharedPtr &target_msg,
                                 const TransformStamped::ConstSharedPtr &camera2odom_transform)
{
}

void TrackerNode::declareParams()
{
}

void TrackerNode::updateParams()
{
}

} //namespace rune

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rune::TrackerNode)