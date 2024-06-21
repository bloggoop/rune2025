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
  geometry_msgs::msg::Pose odom_p;
  geometry_msgs::msg::Pose camera_p;
  camera_p=target_msg->pose;
  tf2::doTransform(camera_p, odom_p, *camera2odom_transform);
  if(tracker_.target_status == TargetStatus::TRACK)
  {
    if ((static_cast<rclcpp::Time>(target_msg->header.stamp) - tracker_.stamp).seconds() > 1)
    {
      //reset
      RCLCPP_INFO(this->get_logger(),
                  "Remove a lost AT: %lf",(static_cast<rclcpp::Time>(target_msg->header.stamp) - tracker_.stamp).seconds());
      tracker_.target_status = TargetStatus::LOST;
      tracker_.ekf.reset(new cv_model::EKF());
      tracker_.ekf->P = cv_model::EKF::MatrixSS::Identity()*1e5;
    }
    // else
    // {
    //   //cv_model::EKF::State x0{odom_p.position.x,odom_p.position.y,odom_p.position.z};
    //   // double distance=std::sqrt(std::pow(x0[0]-last_state[0],2)+std::pow(x0[1]-last_state[1],2)+std:w:pow(x0[2]-last_state[2],2));
    //   // if(distance>0.12)
    //   // {
    //   //   //reset
    //   // }
    // }
  }

  //init filter
  if(tracker_.target_status == TargetStatus::LOST)
  {
    //reset
    cv_model::EKF::State x0;
    x0 << odom_p.position.x,0,odom_p.position.y,0,odom_p.position.z,0;
    if(!tracker_.ekf) tracker_.ekf = std::make_shared<cv_model::EKF>(x0);
    else tracker_.ekf.reset(new cv_model::EKF(x0));
    tracker_.stamp = target_msg->header.stamp;
    tracker_.target_status = TargetStatus::TRACK;
  }

  //predict
  {  
    const auto sampling_time = (static_cast<rclcpp::Time>(target_msg->header.stamp) - tracker_.stamp).to_chrono<std::chrono::microseconds>();
    tracker_.stamp = target_msg->header.stamp;
    const std::chrono::microseconds dt = sampling_time;
    const auto& pre_x = tracker_.ekf->predict(dt);
  }

  //update
  {
    const Eigen::Quaterniond c2o_q={(*camera2odom_transform).transform.rotation.w,(*camera2odom_transform).transform.rotation.x,(*camera2odom_transform).transform.rotation.y,(*camera2odom_transform).transform.rotation.z};
    tracker_.ekf->update({odom_p.position.x,odom_p.position.y,odom_p.position.z},
                         {camera_p.position.x,camera_p.position.y,camera_p.position.z},
                         c2o_q.toRotationMatrix());
    tracker_.target_status = TargetStatus::TRACK;
  }

  //normal check
  {
    if (!tracker_.ekf->isnormal())
    {
      RCLCPP_WARN(this->get_logger(), "ekf is not normal, reset.");
      tracker_.target_status = TargetStatus::LOST;
      tracker_.ekf.reset(new cv_model::EKF());
    }
  }

  //publish
  {

  }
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