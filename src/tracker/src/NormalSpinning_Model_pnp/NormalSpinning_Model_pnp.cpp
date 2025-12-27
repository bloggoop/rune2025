/*
 * @Author: fulkthejulian@gmail.com
 * Created by Yu Dian on December 25, 2025.
 * Finished by Yu Dian on December 27, 2025.
 * LastEditTime: 2025-12-27 
 * FilePath: src/tracker/include/tracker/NormalSpinning_Model_pnp/NormalSpinning_Model_pnp.hpp
 * Copyright (c) 2025 by Yu Dian (Wings of Dream), All rights reserved.
 */

#include "tracker/include/tracker/NormalSpinning_Model_pnp/NormalSpinning_Model_pnp.hpp"

namespace rm::tracker
{
NormalSpinning_Model_pnp::NormalSpinning_Model_pnp(const rclcpp::NodeOptions& options)
: Node("NormalSpinning_Model_pnp", options)
{
    RCLCPP_INFO(this->get_logger(), "NormalSpinning_Model_pnp node initialized.");
    declareParams();
    checkParams();

    // Build ROS2 Components(maynot used)
    const std::string sub_recognition_units_topic = get_parameter("sub_recognition_units_topic_name").as_string();
    const std::string sub_camera_info_topic   = get_parameter("sub_camera_info_topic_name").as_string();
    const std::string sub_camera2odom_topic = get_parameter("sub_camera2odom_topic_name").as_string();
    const std::string pub_odom_units_topic   = get_parameter("pub_odom_units_topic_name").as_string();
    const std::string pub_odom_tracked_units_topic = get_parameter("pub_odom_tracked_units_topic_name").as_string();

    recognition_units_sub_.subscribe(this, sub_recognition_units_topic);
    camera_info_sub_.subscribe(this, sub_camera_info_topic);
    camera2odom_sub_.subscribe(this, sub_camera2odom_topic);
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), recognition_units_sub_, camera_info_sub_, camera2odom_sub_);
    sync_->registerCallback(&NormalSpinning_Model_pnp::unitsCallback, this);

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
      "/debug/tracker/normal_spinning_model_pnp",
      10);

    //Init Tracker
    const double chi_square_threshold = this->get_parameter("normal_spinning_pnp_chi_square_threshold").as_double();
    for (auto & unit_tracker: unit_trackers_)
    {
        unit_tracker.ekf_pnp = std::make_shared<EKF_PNP>(chi_square_threshold);
    }
}

void NormalSpinning_Model_pnp::unitsCallback
(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units,
 const sensor_msgs::msg::CameraInfo::ConstSharedPtr& camera_info_,
 const geometry_msgs::msg::TransformStamped::ConstSharedPtr& camera2odom_transform)
{
    if (camera_units->units.empty())
    {
        RCLCPP_WARN(this->get_logger(), "Camera Units is empty.");
        return;
    }
    if (camera_info_->k.empty() || camera_info_->distortion_model.empty())
    {
        RCLCPP_WARN(this->get_logger(), "Camera INFO is all empty.");
        return;
    }
    //Update Params
    const double chi_square_threshold = this->get_parameter("normal_spinning_pnp_chi_square_threshold").as_double();

    //Remove overdue filter
    for (auto& unit_tracker : unit_trackers_ | std::ranges::views::filter([](const auto& unit_tracker){return unit_tracker.target_status == TargetStatus::TRACK;}))
    {
        if ((static_cast<rclcpp::Time>(camera_units->header.stamp) - unit_tracker.stamp).seconds() > 3)
        {
            RCLCPP_INFO(this->get_logger(), 
                "Remove a lost AT: %lf",
            (static_cast<rclcpp::Time>(camera_units->header.stamp) - unit_tracker.stamp).seconds());
            unit_tracker.target_status = TargetStatus::LOST;
            unit_tracker.ekf_pnp.reset(new EKF_PNP(chi_square_threshold));
        }
    }

    for (int unit_id = 0; unit_id < 8; ++ unit_id)
    {
        if (unit_id == label_2_index_.at("Outpost") ||
            unit_id == label_2_index_.at("Base"))
        {
            continue;
        }

        const auto& camera_unit = camera_units->units.at(unit_id);
        auto& unit_tracker = unit_trackers_.at(unit_id);

        if (camera_unit.armors.empty())
        {
            continue;
        }
        if (camera_unit.armors.size() > 2)
        {
            RCLCPP_WARN(this->get_logger(), "Armor > 2");
            continue;
        }
        //First input
        if (unit_tracker.target_status == TargetStatus::LOST)
        {
            //Get min distance armor for the init
            const auto& min_dist_armor = std::ranges::min_element(
                camera_unit.armors,
                [this](const auto& a1, const auto& a2)
                {
                    double distance1 = dist3D(a1.pose.position, Eigen::Vector3d{0, 0, 0});
                    double distance2 = dist3D(a2.pose.position, Eigen::Vector3d{0, 0, 0});
                    return distance1 < distance2;
                }
            );
            if (camera_unit.armors.end() == min_dist_armor)
            {
                RCLCPP_WARN(this->get_logger(), "Min dist armor NOT FOUND");
                return;
            }

            const auto& position = min_dist_armor->pose.position;
            const auto& orientation = min_dist_armor->pose.orientation;
            const double armor_alpha = Quaterniond2EulerAngle(orientation).yaw;
            EKF_PNP::VectorX x0;
            x0 << position.x, 0.0, position.y, 0.0, position.z, 0.0, 0.1, 0.25, 0.25;
            
            if (!unit_tracker.ekf_pnp)
            {   
                RCLCPP_INFO(this->get_logger(), "EKF shared ptr is null, re-create it.");
                unit_tracker.ekf_pnp = std::make_shared<EKF_PNP>(chi_square_threshold, x0);
            }
        }
    }
}
}