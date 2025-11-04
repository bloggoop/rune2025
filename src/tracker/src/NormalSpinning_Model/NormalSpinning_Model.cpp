/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-04-10 11:00:00
* @LastEditors: Vergissmeinnicht zjz0@outlook.com
* @LastEditTime: 2024-01-06 16:00:00
* @FilePath: src/tracker/src/NormalSpinning_Model/NormalSpinning_Model.cpp
* @Description: Normal Spinning Model Tracker Node.
*
* Copyright (c) 2024 by Zheng Junzhe, All Rights Reserved.
*/

#include "tracker/NormalSpinning_Model/NormalSpinning_Model.hpp"

namespace rm::tracker
{
NormalSpinning_Model::NormalSpinning_Model(const rclcpp::NodeOptions& options)
: Node("NormalSpinning_Model", options)
{
  RCLCPP_INFO(get_logger(), "NormalSpinning_Model Node Started...");

  declareParams();
  checkParams();

  // Build ROS2 Components
  const std::string sub_camera_units_topic = get_parameter("sub_camera_units_topic_name").as_string();
  const std::string sub_odom_units_topic   = get_parameter("sub_odom_units_topic_name").as_string();
  const std::string sub_camera2odom_topic = get_parameter("sub_camera2odom_topic_name").as_string();
  const std::string pub_odom_units_topic   = get_parameter("pub_odom_units_topic_name").as_string();
  const std::string pub_odom_tracked_units_topic = get_parameter("pub_odom_tracked_units_topic_name").as_string();

  camera_units_sub_.subscribe(this, sub_camera_units_topic);
  odom_units_sub_.subscribe(this, sub_odom_units_topic);
  camera2odom_sub_.subscribe(this, sub_camera2odom_topic);
  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), camera_units_sub_, odom_units_sub_, camera2odom_sub_);
  sync_->registerCallback(&NormalSpinning_Model::unitsCallback, this);

  pub_odom_units_ =
    this->create_publisher<autoaim_sys_interfaces::msg::Units>(
      pub_odom_units_topic,
      10);
  pub_odom_tracked_units_ =
    this->create_publisher<autoaim_sys_interfaces::msg::TrackedSpinningUnits>(
      pub_odom_tracked_units_topic,
      10);
  pub_debug_msg_ =
    this->create_publisher<autoaim_sys_interfaces::msg::NormalSpinningTrackerDebug>(
      "/debug/tracker/normal_spinning_model",
      10);
  // Init Tracker
  const double chi_square_threshold = this->get_parameter("normal_spinning_model_chi_square_threshold").as_double();
  for (auto& unit_tracker : unit_trackers_)
  {
    unit_tracker.ekf = std::make_shared<EKF>(chi_square_threshold);
  }
}

void NormalSpinning_Model::unitsCallback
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
  
  // Update Params
  const double chi_square_threshold = this->get_parameter("normal_spinning_model_chi_square_threshold").as_double();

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
      unit_tracker.ekf.reset(new EKF(chi_square_threshold));
    }
  }

  // Tracker
  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    // Normal Spinning Model Tracker only track units whitch have four armors
    if (unit_id == label_2_index_.at("Outpost") ||
        unit_id == label_2_index_.at("Base"))
    {
      continue;
    }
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
    // Recognizer most identify two armors
    if (camera_unit.armors.size() > 2)
    {
      RCLCPP_WARN(this->get_logger(), "Armor > 2");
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
      if (odom_unit.armors.end() == min_dist_armor )
      {
        RCLCPP_WARN(this->get_logger(), "Min dist armor NOT FOUND");
        return;
      }

      const auto& p = min_dist_armor->pose.position;
      const auto& o = min_dist_armor->pose.orientation;
      const double armor_alpha = Quaterniond2EulerAngle(o).yaw;
      EKF::VectorX x0;
      x0 << p.x, 0, p.y, 0, p.z, 0, 0.1, armor_alpha, 0, 0.25, 0.25;
      unit_tracker.last_yaw = armor_alpha;
      
      if (!unit_tracker.ekf)
      {
        RCLCPP_WARN(this->get_logger(), "Ekf SharePtr is nullptr");
        unit_tracker.ekf = std::make_shared<EKF>(chi_square_threshold, x0);
      }
      else
      {
        unit_tracker.ekf.reset(new EKF(chi_square_threshold, x0));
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

        const double p_sigma_x = this->get_parameter("normal_spinning_model_process_sigma_x").as_double();
        const double p_sigma_y = this->get_parameter("normal_spinning_model_process_sigma_y").as_double();
        const double p_sigma_z = this->get_parameter("normal_spinning_model_process_sigma_z").as_double();
        const double p_sigma_pz = this->get_parameter("normal_spinning_model_process_sigma_pz").as_double();
        const double p_sigma_alpha = this->get_parameter("normal_spinning_model_process_sigma_alpha").as_double();
        const double p_sigma_r = this->get_parameter("normal_spinning_model_process_sigma_r").as_double();
        unit_tracker.ekf->updateQ(dt, {p_sigma_x, p_sigma_y, p_sigma_z, p_sigma_pz, p_sigma_alpha, p_sigma_r});
        unit_tracker.ekf->predict(EKF::Predict(dt));
      }
      // Get Tracked Armor
      autoaim_sys_interfaces::msg::Armor tracked_odom_armor;
      autoaim_sys_interfaces::msg::Armor tracked_camera_armor;
      if (odom_unit.armors.size() == 2)
      {
        double yaw1 = Quaterniond2EulerAngle(odom_unit.armors.at(0).pose.orientation).yaw;
        double yaw2 = Quaterniond2EulerAngle(odom_unit.armors.at(1).pose.orientation).yaw;
        double yaw_diff_1 = std::abs(std_rad(yaw1 - unit_tracker.last_yaw));
        double yaw_diff_2 = std::abs(std_rad(yaw2 - unit_tracker.last_yaw));
        int id = (yaw_diff_1 < yaw_diff_2) ? 0 : 1;

        tracked_camera_armor = camera_unit.armors.at(id);
        tracked_odom_armor = odom_unit.armors.at(id);
      }
      else if (odom_unit.armors.size() == 1)
      {
        tracked_camera_armor = camera_unit.armors.at(0);
        tracked_odom_armor = odom_unit.armors.at(0);
      }
      else
      {
        RCLCPP_WARN(this->get_logger(), "Odom Armor Size Error");
        continue;
      }

      // Judge Switch
   
      // Measure
      {
        const auto& rot = camera2odom_transform->transform.rotation;
        const double m_sigma_r = this->get_parameter("normal_spinning_model_measurement_sigma_r").as_double();
        const double m_sigma_theta = this->get_parameter("normal_spinning_model_measurement_sigma_theta").as_double();
        const double m_sigma_phi = this->get_parameter("normal_spinning_model_measurement_sigma_phi").as_double();
        const double m_sigma_alpha = this->get_parameter("normal_spinning_model_measurement_sigma_alpha").as_double();

        const auto& cp = tracked_camera_armor.pose.position;
        unit_tracker.ekf->updateR({cp.x, cp.y, cp.z}, {rot.w, rot.x, rot.y, rot.z}, {m_sigma_r, m_sigma_theta, m_sigma_phi, m_sigma_alpha});

        EKF::VectorZ Z;
        const auto& op = tracked_odom_armor.pose.position;
        const auto& oo = tracked_odom_armor.pose.orientation;   
        Z <<
          op.x,
          op.y,
          op.z,
          Quaterniond2EulerAngle(oo).yaw;

        std::vector<int> possible_armor_ids = {0, 1, 2, 3};

        int best_armor_id = unit_tracker.ekf->findBestArmorId(Z, possible_armor_ids);
        int best_pair_id = best_armor_id % 2;
        unit_tracker.ekf->update(EKF::Measure(best_armor_id), Z);

        unit_tracker.switch_count = best_armor_id;
        unit_tracker.last_yaw = std_rad(Quaterniond2EulerAngle(oo).yaw);
        // RCLCPP_INFO(this->get_logger(), "count: %d", unit_tracker.lkf->ChiSquare_err_count());

        // Debug
        { 
          debug_msg_.header = odom_units->header;
          debug_msg_.observe_theta = std_rad(Quaterniond2EulerAngle(tracked_odom_armor.pose.orientation).yaw);
          auto model = unit_tracker.ekf->Xe();
          auto r = (best_pair_id == 0) ? model[EKF::Predict::R1] : model[EKF::Predict::R2];
          auto z = (best_pair_id == 0) ? model[EKF::Predict::Z] : model[EKF::Predict::Z] + model[EKF::Predict::pZ];
          auto theta = Quaterniond2EulerAngle(oo).yaw;
          debug_msg_.observe_x = model[EKF::Predict::X] - r * std::cos(theta);
          debug_msg_.observe_y = model[EKF::Predict::Y] - r * std::sin(theta);
          debug_msg_.observe_z = z;
          debug_msg_.current_pair_id = unit_tracker.switch_count;
          debug_msg_.real_yaw = theta;
          debug_msg_.observe_theta_model_0 = unit_tracker.ekf->Zp_tmp_debug[0];
          debug_msg_.observe_theta_model_1 = unit_tracker.ekf->Zp_tmp_debug[1];
          debug_msg_.observe_theta_model_2 = unit_tracker.ekf->Zp_tmp_debug[2];
          debug_msg_.observe_theta_model_3 = unit_tracker.ekf->Zp_tmp_debug[3];
          debug_msg_.xp_alpha_debug = unit_tracker.ekf->Xp_alpha_debug;
          debug_msg_.chi_square_0 = unit_tracker.ekf->last_chi_square[0];
          debug_msg_.chi_square_1 = unit_tracker.ekf->last_chi_square[1];
          debug_msg_.chi_square_2 = unit_tracker.ekf->last_chi_square[2];
          debug_msg_.chi_square_3 = unit_tracker.ekf->last_chi_square[3];
          pub_debug_msg_->publish(debug_msg_);
        }
      }
    }
    
    // Filter Output Protect
    {
      if (!unit_tracker.ekf->isnormal())
      {
        RCLCPP_WARN(this->get_logger(), "ekf is not normal, reset.");
        unit_tracker.target_status = TargetStatus::LOST;
        if (!unit_tracker.ekf)
        {
          RCLCPP_WARN(this->get_logger(), "Ekf SharePtr is nullptr");
          unit_tracker.ekf = std::make_shared<EKF>(chi_square_threshold, EKF::VectorX::Zero());
        }
        else
        {
          unit_tracker.ekf.reset(new EKF(chi_square_threshold, EKF::VectorX::Zero()));
        }
      }
    }
  }

  // Publish
  autoaim_sys_interfaces::msg::TrackedSpinningUnits tracked_units_msg;
  tracked_units_msg.header = odom_units->header;
  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    const auto& unit_tracker = unit_trackers_.at(unit_id);
    const auto& odom_unit = odom_units->units.at(unit_id);
    // Protect
    if (odom_unit.armors.empty()) continue;

    auto& tracked_unit_msg = tracked_units_msg.tracked_units.at(unit_id);
    if (unit_tracker.target_status == TargetStatus::LOST) continue;
    
    tracked_unit_msg.header = odom_units->header;
    tracked_unit_msg.unit_type = odom_unit.unit_type;
    tracked_unit_msg.armor_size = unit_tracker.armor_size;
    tracked_unit_msg.is_tracked = true;

    autoaim_sys_interfaces::msg::SpinningState tracked_spinning_state_msg;
    const auto& Xe = unit_tracker.ekf->Xe();
    tracked_spinning_state_msg.center_x  = Xe[EKF::Predict::X];
    tracked_spinning_state_msg.center_dx = Xe[EKF::Predict::dX];
    tracked_spinning_state_msg.center_y  = Xe[EKF::Predict::Y];
    tracked_spinning_state_msg.center_dy = Xe[EKF::Predict::dY];
    tracked_spinning_state_msg.center_z  = Xe[EKF::Predict::Z];
    tracked_spinning_state_msg.center_dz = Xe[EKF::Predict::dZ];
    tracked_spinning_state_msg.z1        = Xe[EKF::Predict::Z];
    tracked_spinning_state_msg.z2        = Xe[EKF::Predict::Z] + Xe[EKF::Predict::pZ];
    tracked_spinning_state_msg.pz        = Xe[EKF::Predict::pZ];
    tracked_spinning_state_msg.theta = std_rad(Xe[EKF::Predict::ALPHA]);
    tracked_spinning_state_msg.dtheta = Xe[EKF::Predict::dALPHA];
    tracked_spinning_state_msg.r1 = Xe[EKF::Predict::R1];
    tracked_spinning_state_msg.r2 = Xe[EKF::Predict::R2];
    tracked_unit_msg.spinning_state = tracked_spinning_state_msg;
    tracked_unit_msg.switch_count = unit_tracker.switch_count;
  }

  pub_odom_tracked_units_->publish(tracked_units_msg);
} 
} // namespace rm::tracker

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::tracker::NormalSpinning_Model)