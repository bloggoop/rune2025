/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-04-10 11:00:00
* @LastEditors: Vergissmeinnicht zjz0@outlook.com
* @LastEditTime: 2024-01-06 16:00:00
* @FilePath: src/tracker/src/CV_Model/CV_Model.cpp
* @Description: CV Model Tracker Node.
*
* Copyright (c) 2024 by Zheng Junzhe, All Rights Reserved.
*/

#include "tracker/CV_Model/CV_Model.hpp"

namespace rm::tracker
{
CV_Model::CV_Model(const rclcpp::NodeOptions& options)
: Node("CV_Model", options)
{
  RCLCPP_INFO(get_logger(), "CV_Model Node Started...");

  declareParams();
  checkParams();

  // Build ROS2 Components
  const std::string sub_camera_units_topic = get_parameter("sub_camera_units_topic_name").as_string();
  const std::string sub_odom_units_topic   = get_parameter("sub_odom_units_topic_name").as_string();
  const std::string sub_camera2odom_topic  = get_parameter("sub_camera2odom_topic_name").as_string();
  const std::string pub_odom_units_topic   = get_parameter("pub_odom_units_topic_name").as_string();
  const std::string pub_odom_tracked_units_topic = get_parameter("pub_odom_tracked_units_topic_name").as_string();

  camera_units_sub_.subscribe(this, sub_camera_units_topic);
  odom_units_sub_.subscribe(this, sub_odom_units_topic);
  camera2odom_sub_.subscribe(this, sub_camera2odom_topic);
  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), camera_units_sub_, odom_units_sub_, camera2odom_sub_);
  sync_->registerCallback(&CV_Model::unitsCallback, this);

  pub_odom_units_ =
    this->create_publisher<autoaim_sys_interfaces::msg::Units>(
      pub_odom_units_topic,
      10);
  pub_odom_tracked_units_ =
    this->create_publisher<autoaim_sys_interfaces::msg::TrackedUnits>(
      pub_odom_tracked_units_topic,
      10);

  const std::string debug_topic = get_parameter("debug_topic").as_string();
  pub_cv_tracker_debug_ =
    this->create_publisher<autoaim_sys_interfaces::msg::CvTrackerDebug>(debug_topic, 10);
  // Init Tracker
  // const double chi_square_threshold = this->get_parameter("cv_model_chi_square_threshold").as_double();
  for (auto& unit_tracker : unit_trackers_)
  {
    unit_tracker.lkf = std::make_shared<LKF>();
  }
}

void CV_Model::unitsCallback
(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units,
 const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& odom_units,
 const geometry_msgs::msg::TransformStamped::ConstSharedPtr& camera2odom_transform)
{
  // Protect
  if (camera_units->units.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Camera Units is empty.");
    return;
  }
  if (odom_units->units.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Odom Units is empty.");
    return;
  }
  
  // Debug Data
  {
    pub_cv_tracker_debug_->publish(cv_tracker_debug_msg_);
  }

  // Remove overdue filter
  for (auto& unit_tracker : unit_trackers_ | std::ranges::views::filter([](const auto& unit_tracker){ return unit_tracker.target_status == TargetStatus::TRACK; }))
  {
    if ((static_cast<rclcpp::Time>(camera_units->header.stamp) - unit_tracker.stamp).seconds() > 3)
    {
      RCLCPP_INFO(this->get_logger(),
        "Remove a lost AT: %lf",
        (static_cast<rclcpp::Time>(camera_units->header.stamp) - unit_tracker.stamp).seconds());
      unit_tracker.target_status = TargetStatus::LOST;
      unit_tracker.last_yaw = 0;
      unit_tracker.lkf.reset(new LKF());
    }
  }

  // Tracker
  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    // Match
    const auto& camera_unit = camera_units->units.at(unit_id);
    const auto& odom_unit = odom_units->units.at(unit_id);
    auto& unit_tracker = unit_trackers_.at(unit_id);

    // Protect
    if (camera_unit.armors.empty() || odom_unit.armors.empty())
    {
      continue;
    }
    if (camera_unit.armors.size() != odom_unit.armors.size())
    {
      RCLCPP_WARN(
        this->get_logger(), 
        "Camera Size(%ld) != Odom Size(%ld), Frame Convert Error",
        camera_unit.armors.size(), odom_unit.armors.size());
      continue;
    }
    // 识别器最多识别两块装甲板
    if (camera_unit.armors.size() > 2)
    {
      RCLCPP_WARN(
        this->get_logger(), 
        "Armor > 2");
      continue;
    }
    // First Input
    if (unit_tracker.target_status == TargetStatus::LOST)
    {
      // Get min dist armor for init
      const auto& min_dist_armor = std::ranges::min_element(
        odom_unit.armors,
        [this](const auto& a1, const auto& a2)
        {
          double dist1 = dist3D(a1.pose.position, Eigen::Vector3d{0,0,0});
          double dist2 = dist3D(a2.pose.position, Eigen::Vector3d{0,0,0});
          return dist1 < dist2;
        });
      if (odom_unit.armors.end() == min_dist_armor)
      {
        RCLCPP_WARN(this->get_logger(), "Min dist armor NOT FOUND");
        return;
      }

      const auto& p = min_dist_armor->pose.position;
      LKF::VectorX x0;
      x0 << p.x, 0, p.y, 0, p.z, 0;
      
      if (!unit_tracker.lkf)
      {
        RCLCPP_WARN(this->get_logger(), "Lkf SharePtr is nullptr");
        unit_tracker.lkf = std::make_shared<LKF>(x0);
      }
      else
      {
        unit_tracker.lkf.reset(new LKF(x0));
      }

      unit_tracker.stamp = odom_units->header.stamp;
      unit_tracker.unit_type = odom_unit.unit_type;
      unit_tracker.armor_size = min_dist_armor->size;
      unit_tracker.target_status = TargetStatus::TRACK;
    }
    
    // Kalman Filter
    {
      // Predict
      {
        const auto sampling_time = (static_cast<rclcpp::Time>(odom_units->header.stamp) - unit_tracker.stamp).to_chrono<std::chrono::microseconds>();
        unit_tracker.stamp = odom_units->header.stamp;
        const double dt = sampling_time.count() / 1e6; // Unit: second

        const double p_sigma_x = this->get_parameter("cv_model_process_sigma_x").as_double();
        const double p_sigma_y = this->get_parameter("cv_model_process_sigma_y").as_double();
        const double p_sigma_z = this->get_parameter("cv_model_process_sigma_z").as_double();
        unit_tracker.lkf->updateQ(dt, {p_sigma_x, p_sigma_y, p_sigma_z});
        unit_tracker.lkf->predict(LKF::Predict(dt));
      }
      // Measure
      {
        std::vector<Eigen::Vector3d> camera_points;
        std::ranges::for_each(
          camera_unit.armors,
          [&camera_points](const auto& armor)
          {
            const auto& p = armor.pose.position;
            camera_points.emplace_back(p.x, p.y, p.z);
          });
        const auto& rot = camera2odom_transform->transform.rotation;
        const double m_sigma_r = this->get_parameter("cv_model_measurement_sigma_r").as_double();
        const double m_sigma_theta = this->get_parameter("cv_model_measurement_sigma_theta").as_double();
        const double m_sigma_phi = this->get_parameter("cv_model_measurement_sigma_phi").as_double();
        unit_tracker.lkf->updateRs(camera_points, {rot.w, rot.x, rot.y, rot.z}, {m_sigma_r, m_sigma_theta, m_sigma_phi});

        std::vector<LKF::VectorZ> Zs;
        std::ranges::for_each(
          odom_unit.armors,
          [&Zs](const auto& armor)
          {
            const auto& p = armor.pose.position;
            Zs.emplace_back(p.x, p.y, p.z);
          });
        const double chi_square_threshold = chi_square_map_.at(odom_unit.unit_type)();
        unit_tracker.lkf->update(LKF::Measure(), Zs, chi_square_threshold);
        // RCLCPP_INFO(this->get_logger(), "count: %d", unit_tracker.lkf->ChiSquare_err_count());
      }
    }
    
    // Filter Output Protect
    {
      if (!unit_tracker.lkf->isnormal())
      {
        RCLCPP_WARN(this->get_logger(), "lkf is not normal, reset.");
        unit_tracker.target_status = TargetStatus::LOST;
        if (!unit_tracker.lkf)
        {
          RCLCPP_WARN(this->get_logger(), "Lkf SharePtr is nullptr");
          unit_tracker.lkf = std::make_shared<LKF>(LKF::VectorX::Zero());
        }
        else
        {
          unit_tracker.lkf.reset(new LKF(LKF::VectorX::Zero()));
        }
      }
    }
  }

  // Publish
  autoaim_sys_interfaces::msg::TrackedUnits tracked_units_msg;
  tracked_units_msg.header = odom_units->header;
  for (int i = 0; i < 8; ++i)
  {
    const auto& unit_tracker = unit_trackers_.at(i);
    const auto& odom_unit = odom_units->units.at(i);
    // Protect
    if (odom_unit.armors.empty()) continue;

    auto& tracked_unit_msg = tracked_units_msg.tracked_units.at(i);

    if (unit_tracker.target_status == TargetStatus::LOST) continue;
    
    tracked_unit_msg.header = odom_units->header;
    tracked_unit_msg.unit_type = odom_unit.unit_type;
    tracked_unit_msg.is_tracked = true;

    autoaim_sys_interfaces::msg::TrackedArmor tracked_armor_msg;
    tracked_armor_msg.label = unit_tracker.armor_label;
    tracked_armor_msg.size = unit_tracker.armor_size;
    const auto& Xe = unit_tracker.lkf->Xe();
    tracked_armor_msg.target_state.x  = Xe[LKF::Predict::X];
    tracked_armor_msg.target_state.dx = Xe[LKF::Predict::dX];
    tracked_armor_msg.target_state.y  = Xe[LKF::Predict::Y];
    tracked_armor_msg.target_state.dy = Xe[LKF::Predict::dY];
    tracked_armor_msg.target_state.z  = Xe[LKF::Predict::Z];
    tracked_armor_msg.target_state.dz = Xe[LKF::Predict::dZ];
    tracked_unit_msg.tracked_armor = tracked_armor_msg;
    tracked_unit_msg.chi_square_count = unit_tracker.lkf->ChiSquare_err_count();
    cv_tracker_debug_msg_.chi_square_r.at(i) = unit_trackers_.at(i).lkf->ChiSquare();
  }

  pub_odom_tracked_units_->publish(tracked_units_msg);
} 
} // namespace rm::tracker

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::tracker::CV_Model)