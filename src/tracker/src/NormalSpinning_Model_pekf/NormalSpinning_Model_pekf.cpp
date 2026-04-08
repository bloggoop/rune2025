/*
 * @Author: fulkthejulian@gmail.com
 * Created by Yu Dian on December 25, 2025.
 * Finished by Yu Dian on December 28, 2025.
 * LastEditTime: 2025-12-28 15:30:00 
 * FilePath: src/tracker/include/tracker/NormalSpinning_Model_pekf/NormalSpinning_Model_pekf.hpp
 * Copyright (c) 2025 by Yu Dian (Wings of Dream), All rights reserved.
 */

#include "tracker/NormalSpinning_Model_pekf/NormalSpinning_Model_pekf.hpp"

namespace rm::tracker
{
NormalSpinning_Model_pekf::NormalSpinning_Model_pekf(const rclcpp::NodeOptions& options)
: Node("NormalSpinning_Model_pekf", options)
{
    RCLCPP_INFO(this->get_logger(), "NormalSpinning_Model_pekf node initialized.");
    declareParams();
    checkParams();

    // Build ROS2 Components(maynot used)
    const std::string sub_recognition_units_topic = get_parameter("sub_recognition_units_topic_name").as_string();
    const std::string sub_camera_info_topic   = get_parameter("sub_camera_info_topic_name").as_string();
    const std::string sub_camera2odom_topic = get_parameter("sub_camera2odom_topic_name").as_string();
    const std::string sub_odom_units_topic = get_parameter("sub_odom_units_topic_name").as_string();
    
    const std::string pub_odom_units_topic   = get_parameter("pub_odom_units_topic_name").as_string();
    const std::string pub_odom_tracked_units_topic = get_parameter("pub_odom_tracked_units_topic_name").as_string();

    recognition_units_sub_.subscribe(this, sub_recognition_units_topic);
    odom_units_sub_.subscribe(this, sub_odom_units_topic);
    camera_info_sub_.subscribe(this, sub_camera_info_topic, rmw_qos_profile_sensor_data);
    camera2odom_sub_.subscribe(this, sub_camera2odom_topic);
    
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), recognition_units_sub_, odom_units_sub_, camera_info_sub_, camera2odom_sub_);
    sync_->registerCallback(&NormalSpinning_Model_pekf::unitsCallback, this);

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
      "/debug/tracker/normal_spinning_model_pekf",
      10);

    //Init Tracker
    const double chi_square_threshold = this->get_parameter("normal_spinning_model_pekf_chi_square_threshold").as_double();
    for (auto & unit_tracker: unit_trackers_)
    {
        unit_tracker.ekf_pekf = std::make_shared<EKF_PEKF>(chi_square_threshold);
    }
}

void NormalSpinning_Model_pekf::unitsCallback
(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units,
 const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& odom_units,
 const sensor_msgs::msg::CameraInfo::ConstSharedPtr& camera_info_,
 const geometry_msgs::msg::TransformStamped::ConstSharedPtr& camera2odom_transform)
{
    //Protect Input Data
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

    // Update Params
    const double chi_square_threshold = this->get_parameter("normal_spinning_model_pekf_chi_square_threshold").as_double();


    const auto& rotation_camera2odom = camera2odom_transform->transform.rotation;
    //Camera Intrinsic Matrix
    Eigen::Matrix3d camera_K;
    camera_K << 
        camera_info_->k.at(0),                   0.0, camera_info_->k.at(2),
                          0.0, camera_info_->k.at(4), camera_info_->k.at(5),
                          0.0,                   0.0,                   1.0;
    // std::clog << "Camera K: \n" << camera_K << std::endl;
    //camera Distortion Coefficient
    Eigen::Vector<double, 5> distort_coefficient(camera_info_->d.size());
    for (size_t i = 0; i < camera_info_->d.size(); ++ i)
    {
        distort_coefficient(i) = camera_info_->d.at(i);
    }

    //Camera to Odom Rotation Matrix
    Eigen::Matrix3d camera2odom_rotation;
    camera2odom_rotation = Eigen::Quaterniond(
        rotation_camera2odom.w,
        rotation_camera2odom.x,
        rotation_camera2odom.y,
        rotation_camera2odom.z
    ).toRotationMatrix();

    //Camera to Odom Translation Vector
    Eigen::Vector3d camera2odom_translation;
    camera2odom_translation <<
        camera2odom_transform->transform.translation.x,
        camera2odom_transform->transform.translation.y,
        camera2odom_transform->transform.translation.z;

    //Remove overdue filter
    for (auto& unit_tracker : unit_trackers_ | std::ranges::views::filter([](const auto& unit_tracker){return unit_tracker.target_status == TargetStatus::TRACK;}))
    {
        if ((static_cast<rclcpp::Time>(camera_units->header.stamp) - unit_tracker.stamp).seconds() > 3)
        {
            RCLCPP_INFO(this->get_logger(), 
                "Remove a lost AT: %lf",
            (static_cast<rclcpp::Time>(camera_units->header.stamp) - unit_tracker.stamp).seconds());
            unit_tracker.target_status = TargetStatus::LOST;
            unit_tracker.last_yaw = 0;
            unit_tracker.ekf_pekf.reset(new EKF_PEKF(chi_square_threshold));
        }
    }

    //Tracker each unit
    for (int unit_id = 0; unit_id < 8; ++ unit_id)
    {
        //Normal Spinning Model does not track Outpost and Base
        if (unit_id == label_2_index_.at("Outpost") ||
            unit_id == label_2_index_.at("Base"))
        {
            continue;
        }

        const auto& camera_unit = camera_units->units.at(unit_id);
        const auto& odom_unit = odom_units->units.at(unit_id);
        auto& unit_tracker = unit_trackers_.at(unit_id);

        if (camera_unit.armors.empty() || odom_unit.armors.empty())
        {
            continue;
        }
        if (camera_unit.armors.size() != odom_unit.armors.size())
        {
            RCLCPP_WARN(this->get_logger(), 
                        "Camera Size(%ld) != Odom Size(%ld), Frame Convert Error",
                        camera_unit.armors.size(), odom_unit.armors.size());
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
                odom_unit.armors,
                [this](const auto& a1, const auto& a2)
                {
                    double distance1 = dist3D(a1.pose.position, Eigen::Vector3d{0, 0, 0});
                    double distance2 = dist3D(a2.pose.position, Eigen::Vector3d{0, 0, 0});
                    return distance1 < distance2;
                }
            );
            if (odom_unit.armors.end() == min_dist_armor)
            {
                RCLCPP_WARN(this->get_logger(), "Min dist armor NOT FOUND");
                return;
            }

            const auto& position = min_dist_armor->pose.position;
            const auto& orientation = min_dist_armor->pose.orientation;
            const double armor_alpha = Quaterniond2EulerAngle(orientation).yaw;

            EKF_PEKF::VectorX x0;            
            x0 << position.x, 0.0, position.y, 0.0, position.z, 0.0, 0.1, armor_alpha, 0.0, 0.25, 0.25;
            unit_tracker.last_yaw = armor_alpha;
            if (!unit_tracker.ekf_pekf)
            {   
                RCLCPP_INFO(this->get_logger(), "EKF shared ptr is null, re-create it.");
                unit_tracker.ekf_pekf = std::make_shared<EKF_PEKF>(chi_square_threshold, x0);
            }
            else
            {
                unit_tracker.ekf_pekf.reset(new EKF_PEKF(chi_square_threshold, x0));
            }

            unit_tracker.stamp = camera_units->header.stamp;
            unit_tracker.unit_type = camera_unit.unit_type;
            unit_tracker.armor_size = min_dist_armor->size;
            unit_tracker.target_status = TargetStatus::TRACK;
        }
        
        //Kalman Filter
        {
            //Predict
            {
                const auto sampling_time = (static_cast<rclcpp::Time>(camera_units->header.stamp) - unit_tracker.stamp).to_chrono<std::chrono::microseconds>();
                unit_tracker.stamp = camera_units->header.stamp;
                const double dt = sampling_time.count() / 1e6;

                const double p_sigma_x = this->get_parameter("normal_spinning_model_pekf_process_sigma_x").as_double();
                const double p_sigma_y = this->get_parameter("normal_spinning_model_pekf_process_sigma_y").as_double();
                const double p_sigma_z = this->get_parameter("normal_spinning_model_pekf_process_sigma_z").as_double();
                const double p_sigma_pz = this->get_parameter("normal_spinning_model_pekf_process_sigma_pz").as_double();
                const double p_sigma_alpha = this->get_parameter("normal_spinning_model_pekf_process_sigma_alpha").as_double();
                const double p_sigma_r = this->get_parameter("normal_spinning_model_pekf_process_sigma_r").as_double();
                unit_tracker.ekf_pekf->updateQ(dt, {p_sigma_x, p_sigma_y, p_sigma_z, p_sigma_pz, p_sigma_alpha, p_sigma_r});
                unit_tracker.ekf_pekf->predict(EKF_PEKF::Predict(dt));
            }

            //Get Tracked Armor;
            autoaim_sys_interfaces::msg::Armor tracked_odom_armor;
            autoaim_sys_interfaces::msg::Armor tracked_camera_armor;
            if(odom_unit.armors.size() == 2)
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
                RCLCPP_WARN(this->get_logger(), "Camera Armor Size Error");
                continue;
            }
            //Judge Switch

            //Measure
            {
                Eigen::Matrix<double, 4, 3> armor_points;
                for (size_t i = 0; i < tracked_camera_armor.object_points.size(); ++ i)
                {
                    armor_points(i, 0) = tracked_camera_armor.object_points.at(i).z / 1e3;
                    armor_points(i, 1) = - tracked_camera_armor.object_points.at(i).x / 1e3;
                    armor_points(i, 2) = - tracked_camera_armor.object_points.at(i).y / 1e3;
                }
                // std::clog << "Armor Points: \n" << armor_points << std::endl;

                cv::Mat cv_camera_matrix = cv::Mat(3, 3, CV_64F);
                for (int r = 0; r < 3; ++ r)
                {
                    for (int c = 0; c < 3; ++ c)
                    {
                        cv_camera_matrix.at<double>(r, c) = camera_K(r, c);
                    }
                }

                cv::Mat cv_distort_coeffs = cv::Mat(camera_info_->d.size(), 1, CV_64F);
                for (size_t i = 0; i < camera_info_->d.size(); ++ i)
                {
                    cv_distort_coeffs.at<double>(0, i) = camera_info_->d.at(i);
                }   

        
                Eigen::Matrix<double, 4, 2> image_points;
                for (size_t i = 0; i < 4; ++ i)
                {
                    image_points(i, 0) = tracked_camera_armor.armor_angle_points.at(i * 2);
                    image_points(i, 1) = tracked_camera_armor.armor_angle_points.at(i * 2 + 1);
                }
                // std::clog << "Image Points: \n" << image_points << std::endl;
                
                Eigen::Matrix<double, 4, 2> undistorted_image_points;
                {
                    std::vector<cv::Point2f> src_points;
                    std::vector<cv::Point2f> dst_points;
                    for (size_t i = 0; i < 4; ++ i)
                    {
                        src_points.emplace_back(
                            static_cast<float>(image_points(i, 0)),
                            static_cast<float>(image_points(i, 1))
                        );
                    }
                    cv::undistortPoints(
                        src_points,
                        dst_points,
                        cv_camera_matrix,
                        cv_distort_coeffs,
                        cv::noArray(),
                        cv_camera_matrix
                    );
                    for (size_t i = 0; i < 4; ++ i)
                    {
                        undistorted_image_points(i, 0) = static_cast<double>(dst_points.at(i).x);
                        undistorted_image_points(i, 1) = static_cast<double>(dst_points.at(i).y);
                    }
                }

                // std::clog << "Undistorted Image Points: \n" << undistorted_image_points << std::endl;

                const double k_base = this->get_parameter("normal_spinning_model_pekf_measurement_k_base").as_double();
                const double k_distance = this->get_parameter("normal_spinning_model_pekf_measurement_k_distance").as_double();
                const double k_angle = this->get_parameter("normal_spinning_model_pekf_measurement_k_angle").as_double();
    
                const double k_x = this->get_parameter("normal_spinning_model_pekf_measurement_k_x").as_double();
                const double k_y = this->get_parameter("normal_spinning_model_pekf_measurement_k_y").as_double();
                const double k_theta = this->get_parameter("normal_spinning_model_pekf_measurement_k_theta").as_double();
                const double k_height = this->get_parameter("normal_spinning_model_pekf_measurement_k_height").as_double();
                const double k = this->get_parameter("normal_spinning_model_pekf_measurement_k").as_double();



                unit_tracker.ekf_pekf->updateR({k_base, k_distance, k_angle, k_x, k_y, k_theta, k_height, k}, tracked_camera_armor.left_light_bar, tracked_camera_armor.right_light_bar);
                
                // std::clog << "\033[2J\033[1;1H"; 
                // std::clog << debug_R << std::endl;
                // std::clog << std::flush; 
                


                
                // EKF_PEKF::VectorZ Z;
                // for (size_t i = 0; i < 4; ++ i)
                // {
                //     Z(EKF_PEKF::Measure::u1 + i * 2) = tracked_camera_armor.armor_angle_points.at(i * 2);
                //     Z(EKF_PEKF::Measure::v1 + i * 2) = tracked_camera_armor.armor_angle_points.at(i * 2 + 1);
                // }
                // std::clog << "Z: \n" << Z << std::endl;

                EKF_PEKF::VectorZ Z;
                for (size_t i = 0; i < 4; ++ i)
                {
                    Z(EKF_PEKF::Measure::u1 + i * 2) = undistorted_image_points(i, 0);
                    Z(EKF_PEKF::Measure::v1 + i * 2) = undistorted_image_points(i, 1);
                }
                // std::clog << "Undistorted Z: \n" << Z << std::endl;
                
                int best_armor_id = unit_tracker.ekf_pekf->findBestArmorId(Z, camera_K,
                                                                         armor_points,
                                                                         distort_coefficient,
                                                                         camera2odom_rotation,
                                                                         camera2odom_translation);
                int best_pair_id = best_armor_id % 2;
                unit_tracker.ekf_pekf->updateExtrinsics(camera2odom_rotation, camera2odom_translation);
                unit_tracker.ekf_pekf->update(EKF_PEKF::Measure(best_armor_id,
                                             camera_K,
                                             armor_points,
                                             distort_coefficient,
                                             camera2odom_rotation,
                                             camera2odom_translation), Z);

                // auto Xe = unit_tracker.ekf_pekf->Xe();

                // Eigen::Vector3d predicted_position;
                // predicted_position << Xe[EKF_PEKF::Predict::X], Xe[EKF_PEKF::Predict::Y], Xe[EKF_PEKF::Predict::Z];
                
                // Eigen::Vector3d predicted_position_camera;
                // predicted_position_camera = camera2odom_rotation.transpose() * (predicted_position - camera2odom_translation);

                // if (predicted_position_camera.x() < 0.5)
                // {
                //     RCLCPP_WARN(this->get_logger(), "Predicted x in Camera Frame is negative, reset EKF.", predicted_position_camera.x());
                    
                //     const auto& pekf_position = tracked_odom_armor.pose.position;

                //     Xe[EKF_PEKF::Predict::X] = pekf_position.x;
                //     Xe[EKF_PEKF::Predict::Y] = pekf_position.y;
                //     Xe[EKF_PEKF::Predict::Z] = pekf_position.z;

                //     Xe[EKF_PEKF::Predict::dX] = 0.0;
                //     Xe[EKF_PEKF::Predict::dY] = 0.0;
                //     Xe[EKF_PEKF::Predict::dZ] = 0.0;
                //     Xe[EKF_PEKF::Predict::dALPHA] = 0.0;
                //     std::clog << "Reset to PEKF Position: " << pekf_position.x << ", " << pekf_position.y << ", " << pekf_position.z << std::endl;
                //     unit_tracker.ekf_pekf.reset(new EKF_PEKF(chi_square_threshold, Xe));
                   
                // }
                
                // debug_msg_.m_err = unit_tracker.ekf_pekf->getErrZ().array().abs().sum() / 8;
                // auto Xe = unit_tracker.ekf_pekf->Xe();

                // Eigen::Vector3d predicted_position;
                // predicted_position << Xe[EKF_PEKF::Predict::X], Xe[EKF_PEKF::Predict::Y], Xe[EKF_PEKF::Predict::Z];
                
                // Eigen::Vector3d predicted_position_camera;
                // predicted_position_camera = camera2odom_rotation.transpose() * (predicted_position - camera2odom_translation);

                // if (predicted_position_camera.x() < 0.5)
                // {
                //     RCLCPP_WARN(this->get_logger(), "Predicted x in Camera Frame is negative, reset EKF.", predicted_position_camera.x());
                    
                //     const auto& pekf_position = tracked_odom_armor.pose.position;

                //     Xe[EKF_PEKF::Predict::X] = pekf_position.x;
                //     Xe[EKF_PEKF::Predict::Y] = pekf_position.y;
                //     Xe[EKF_PEKF::Predict::Z] = pekf_position.z;

                //     Xe[EKF_PEKF::Predict::dX] = 0.0;
                //     Xe[EKF_PEKF::Predict::dY] = 0.0;
                //     Xe[EKF_PEKF::Predict::dZ] = 0.0;
                //     Xe[EKF_PEKF::Predict::dALPHA] = 0.0;
                //     std::clog << "Reset to PEKF Position: " << pekf_position.x << ", " << pekf_position.y << ", " << pekf_position.z << std::endl;
                //     unit_tracker.ekf_pekf.reset(new EKF_PEKF(chi_square_threshold, Xe));
                   
                // }
                
                unit_tracker.switch_count = best_armor_id;
                unit_tracker.last_yaw = std_rad(Quaterniond2EulerAngle(tracked_odom_armor.pose.orientation).yaw);

                //debug
                {   
                    auto model = unit_tracker.ekf_pekf->Xe();
                    auto r = (best_pair_id == 0) ? model[EKF_PEKF::Predict::R1] : model[EKF_PEKF::Predict::R2];
                    auto z = (best_pair_id == 0) ? model[EKF_PEKF::Predict::Z] : model[EKF_PEKF::Predict::Z] + model[EKF_PEKF::Predict::pZ];
                    debug_msg_.current_pair_id = unit_tracker.switch_count;
                    pub_debug_msg_->publish(debug_msg_);
                }

            }

        }
        {
            if (!unit_tracker.ekf_pekf->isnormal())
            {
                RCLCPP_WARN(this->get_logger(), "ekf is not normal, reset.");
                unit_tracker.target_status = TargetStatus::LOST;
                if(!unit_tracker.ekf_pekf)
                {
                    unit_tracker.ekf_pekf = std::make_shared<EKF_PEKF>(chi_square_threshold, EKF_PEKF::VectorX::Zero());
                }
                else
                {
                    unit_tracker.ekf_pekf.reset(new EKF_PEKF(chi_square_threshold, EKF_PEKF::VectorX::Zero()));
                }
            }
        }
    }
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
        const auto& Xe = unit_tracker.ekf_pekf->Xe();
        tracked_spinning_state_msg.center_x  = Xe[EKF_PEKF::Predict::X];
        tracked_spinning_state_msg.center_dx = Xe[EKF_PEKF::Predict::dX];
        tracked_spinning_state_msg.center_y  = Xe[EKF_PEKF::Predict::Y];
        tracked_spinning_state_msg.center_dy = Xe[EKF_PEKF::Predict::dY];
        tracked_spinning_state_msg.center_z  = Xe[EKF_PEKF::Predict::Z];
        tracked_spinning_state_msg.center_dz = Xe[EKF_PEKF::Predict::dZ];
        tracked_spinning_state_msg.z1        = Xe[EKF_PEKF::Predict::Z];
        tracked_spinning_state_msg.z2        = Xe[EKF_PEKF::Predict::Z] + Xe[EKF_PEKF::Predict::pZ];
        tracked_spinning_state_msg.pz        = Xe[EKF_PEKF::Predict::pZ];
        tracked_spinning_state_msg.theta = std_rad(Xe[EKF_PEKF::Predict::ALPHA]);
        tracked_spinning_state_msg.dtheta = Xe[EKF_PEKF::Predict::dALPHA];
        tracked_spinning_state_msg.r1 = Xe[EKF_PEKF::Predict::R1];
        tracked_spinning_state_msg.r2 = Xe[EKF_PEKF::Predict::R2];
        tracked_unit_msg.spinning_state = tracked_spinning_state_msg;
        tracked_unit_msg.switch_count = unit_tracker.switch_count;
    }
    pub_odom_tracked_units_->publish(tracked_units_msg);
}
}//namespace rm::tracker

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::tracker::NormalSpinning_Model_pekf)