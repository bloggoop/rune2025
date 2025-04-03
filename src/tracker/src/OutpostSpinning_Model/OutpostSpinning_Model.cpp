#include "tracker/OutpostSpinning_Model/OutpostSpinning_Model.hpp"


namespace rm::tracker
{
OutpostSpinning_Model::OutpostSpinning_Model(const rclcpp::NodeOptions & options)
: Node("OutpostSpinning_Model", options)
{
  RCLCPP_INFO(this->get_logger(), "OutpostTracker node start...");
  declareParams();
  checkParams();

  // Build ROS2 Components
  const std::string pub_odom_units_topic = get_parameter("pub_odom_units_topic_name").as_string();
  const std::string pub_odom_tracked_units_topic = get_parameter("pub_odom_tracked_units_topic_name").as_string();
  const std::string sub_camera_units_topic = get_parameter("sub_camera_units_topic_name").as_string();
  const std::string sub_odom_units_topic = get_parameter("sub_odom_units_topic_name").as_string();
  const std::string sub_camera2odom_topic = get_parameter("sub_camera2odom_topic_name").as_string();
  //pub
  pub_odom_units_ =
      this->create_publisher<autoaim_sys_interfaces::msg::Units>(
      pub_odom_units_topic,
      10);
  pub_odom_tracked_units_ =
      this->create_publisher<autoaim_sys_interfaces::msg::TrackedSpinningUnits>(
      pub_odom_tracked_units_topic,
      10);

  pub_debug_yaw_ =
      this->create_publisher<std_msgs::msg::Float64>(
      "debug_outpost_yaw",
      10);

  pub_debug_id_ =
      this->create_publisher<std_msgs::msg::Float64>(
      "debug_id",
      10);
  //sub
  camera_units_sub_.subscribe(this, sub_camera_units_topic);
  odom_units_sub_.subscribe(this, sub_odom_units_topic);
  camera2odom_sub_.subscribe(this, sub_camera2odom_topic);
  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), camera_units_sub_, odom_units_sub_, camera2odom_sub_);
  sync_->registerCallback(&OutpostSpinning_Model::unitsCallback, this);

  //init tracker
  outpost_tracker_.ekf = std::make_shared<Outpost_Model::EKF>();
  spinning_check_ = this->now();
  

  RCLCPP_INFO(this->get_logger(), "OutpostTracker node created over...");
}
void OutpostSpinning_Model::unitsCallback(
  const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units, 
  const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& odom_units,
  const geometry_msgs::msg::TransformStamped::ConstSharedPtr& camera2odom_transform)
{
  // Protect
  if (camera_units->units.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Units is empty.");
    return;
  }
  //Remove overdue filter
  if(outpost_tracker_.target_status == TargetStatus::TRACK)
  {
    if ((static_cast<rclcpp::Time>(camera_units->header.stamp) - outpost_tracker_.stamp).seconds() > 1)
    {
      RCLCPP_INFO(this->get_logger(),
                  "Remove a lost AT: %lf",(static_cast<rclcpp::Time>(camera_units->header.stamp) - outpost_tracker_.stamp).seconds());
      outpost_tracker_.target_status = TargetStatus::LOST;
      outpost_tracker_.last_yaw = 0;
      outpost_tracker_.ekf.reset(new Outpost_Model::EKF());
      outpost_tracker_.ekf->P = Outpost_Model::EKF::MatrixSS::Identity()*1e5;
      outpost_tracker_.spinning_count = 0;
      outpost_tracker_.switch_count = 0;
    }

    //check tracker status
    if(last_check_tracked_time_.seconds()-outpost_tracker_.stamp.seconds()>0.7)
    {
      last_check_tracked_time_=outpost_tracker_.stamp;
      if(std::fabs((*outpost_tracker_.ekf).S_e[5]-0.8*M_PI)>0.1)
      {
        RCLCPP_INFO(this->get_logger(),"Filter error at dtheta");
        outpost_tracker_.target_status = TargetStatus::LOST;
        outpost_tracker_.last_yaw = 0;
        outpost_tracker_.ekf.reset(new Outpost_Model::EKF());
        outpost_tracker_.ekf->P = Outpost_Model::EKF::MatrixSS::Identity()*1e5;
        outpost_tracker_.spinning_count = 0;
        outpost_tracker_.switch_count = 0;
      }
    }
  }
  const auto& camera_unit = camera_units->units.at(5);
  const auto& odom_unit = odom_units->units.at(5);

  if(!(camera_unit.armors.empty()||odom_unit.armors.empty()||camera_unit.armors.size()!=odom_unit.armors.size()||camera_unit.armors.size() > 2))
  {   
    //switch
    flag=0;
    if(camera_unit.armors.size()==1)flag=0;
    else if(camera_unit.armors.size()==2)
    {
      if(odom_unit.armors.at(0).pose.position.z<odom_unit.armors.at(1).pose.position.z)
      {
        flag=0;
      }
      else if(odom_unit.armors.at(0).pose.position.z>odom_unit.armors.at(1).pose.position.z)
      {
        flag=1;
      }
    }
    //init ekf
    if(outpost_tracker_.target_status == TargetStatus::LOST)
    {
      const auto& p = odom_unit.armors.at(flag).pose.position;
      const auto& o = odom_unit.armors.at(flag).pose.orientation;
      Outpost_Model::EKF::State x0;
      x0 << p.x, 0, p.y, 0, std_rad(Quaterniond2EulerAngle(o).yaw), 0;//x,dx,y,dy,yaw,dyaw //std_rad(Quaterniond2EulerAngle(o).yaw)
      // x0<<0,0,0,0,0,0;
      if(!outpost_tracker_.ekf) outpost_tracker_.ekf = std::make_shared<Outpost_Model::EKF>(x0);
      else outpost_tracker_.ekf.reset(new Outpost_Model::EKF(x0));

      outpost_tracker_.stamp = odom_units->header.stamp;
      outpost_tracker_.unit_type = odom_unit.unit_type;
      outpost_tracker_.armor_size = odom_unit.armors.at(flag).size;
      outpost_tracker_.target_status = TargetStatus::TRACK;
      const double sigma_s_x    =this->get_parameter("outpost_model_process_sigma_x").as_double();
      const double sigma_s_y    =this->get_parameter("outpost_model_process_sigma_y").as_double();
      const double sigma_s_theta=this->get_parameter("outpost_model_process_sigma_theta").as_double();
      const double sigma_m_x    =this->get_parameter("outpost_model_measure_sigma_x").as_double();
      const double sigma_m_alpha=this->get_parameter("outpost_model_measure_sigma_alpha").as_double();
      const double sigma_m_beta =this->get_parameter("outpost_model_measure_sigma_beta").as_double();
      const double sigma_m_theta=this->get_parameter("outpost_model_measure_sigma_theta").as_double();
      outpost_tracker_.ekf->updateNoise({
        sigma_s_x,
        sigma_s_y,
        sigma_s_theta,
        sigma_m_x,
        sigma_m_alpha,
        sigma_m_beta,
        sigma_m_theta});
      last_check_tracked_time_=outpost_tracker_.stamp;
    }

    {
      // ekf_predict
      const auto sampling_time = (static_cast<rclcpp::Time>(odom_units->header.stamp) - outpost_tracker_.stamp).to_chrono<std::chrono::microseconds>();
      outpost_tracker_.stamp = odom_units->header.stamp;
      const std::chrono::microseconds dt = sampling_time; // Unit: microsecond
      const auto& pre_x = outpost_tracker_.ekf->predict(dt);
    }
    
    {
      // ekf_update
      // get_angle
      double theta_measure = std_rad(Quaterniond2EulerAngle(odom_unit.armors.at(flag).pose.orientation).yaw);
      if(debug_)
      {
        std_msgs::msg::Float64 msg;
        msg.data=theta_measure;
        pub_debug_yaw_->publish(msg);
      }

      outpost_tracker_.last_yaw = theta_measure;

      double match_z = angle_process(theta_measure, (*outpost_tracker_.ekf).S_e(4));
      if(debug_)
      {
        std_msgs::msg::Float64 msg;
        msg.data=theta_measure;
        pub_debug_yaw_->publish(msg);
      }
      //update
      {
        (*outpost_tracker_.ekf).id_= outpost_tracker_.switch_count%3;
        if(debug_)
        {
          std_msgs::msg::Float64 msg_id;
          msg_id.data=outpost_tracker_.switch_count%3;
          pub_debug_id_->publish(msg_id);
        }
        double alpha = angle_process((*outpost_tracker_.ekf).S_p(4), theta_measure);
        const Eigen::Quaterniond c2o_q={(*camera2odom_transform).transform.rotation.w,(*camera2odom_transform).transform.rotation.x,(*camera2odom_transform).transform.rotation.y,(*camera2odom_transform).transform.rotation.z};
        outpost_tracker_.ekf->update(
          {odom_unit.armors.at(flag).pose.position.x, odom_unit.armors.at(flag).pose.position.y, match_z},
          {camera_unit.armors.at(flag).pose.position.x, camera_unit.armors.at(flag).pose.position.y, camera_unit.armors.at(flag).pose.position.z},
          c2o_q.toRotationMatrix(),
          alpha);
      }
      outpost_tracker_.target_status = TargetStatus::TRACK;
    }
    {
      if (!outpost_tracker_.ekf->isnormal())
      {
        RCLCPP_WARN(this->get_logger(), "op_ekf is not normal, reset.");
        outpost_tracker_.target_status = TargetStatus::LOST;
        outpost_tracker_.ekf.reset(new Outpost_Model::EKF());
      }
    }
  }
  // else
  // {
  //   RCLCPP_WARN(this->get_logger(),"Outpost Armors Status ODD");
  // }
  //publish
  autoaim_sys_interfaces::msg::TrackedSpinningUnits tracked_units_msg;
  tracked_units_msg.header = odom_units->header;
  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    auto& tracked_unit_msg = tracked_units_msg.tracked_units.at(unit_id);
    if(unit_id != 5)
    {
      tracked_unit_msg.is_tracked = false;
      continue;
    }
    const auto& unit_tracker = outpost_tracker_;
    const auto& odom_unit = odom_units->units.at(unit_id);

    if (odom_unit.armors.empty())
    {
      tracked_unit_msg.is_tracked = false;
      continue;
    }

    if (unit_tracker.target_status == TargetStatus::LOST) continue;
    
    tracked_unit_msg.header = odom_units->header;
    tracked_unit_msg.unit_type = odom_unit.unit_type;
    tracked_unit_msg.is_tracked = true;

    autoaim_sys_interfaces::msg::SpinningState tracked_spinning_state_msg;
    const auto& filter_x = (*unit_tracker.ekf).S_e;
    tracked_spinning_state_msg.center_x  = filter_x[0];
    tracked_spinning_state_msg.center_dx = filter_x[1];
    tracked_spinning_state_msg.center_y  = filter_x[2];
    tracked_spinning_state_msg.center_dy = filter_x[3];
    tracked_spinning_state_msg.center_z  = odom_unit.armors.at(flag).pose.position.z;
    tracked_spinning_state_msg.center_dz = 0;
    tracked_spinning_state_msg.theta     = std_rad(filter_x[4]);
    tracked_spinning_state_msg.dtheta    = filter_x[5];
    tracked_spinning_state_msg.r1        = 0.2765;
    tracked_spinning_state_msg.r2        = 0.2765;
    
    tracked_unit_msg.spinning_state = tracked_spinning_state_msg;
  }
  pub_odom_tracked_units_->publish(tracked_units_msg);
}
}
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm::tracker::OutpostSpinning_Model)