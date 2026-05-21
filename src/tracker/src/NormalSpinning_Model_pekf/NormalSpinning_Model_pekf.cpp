/*
 * @Author: fulkthejulian@gmail.com
 * Created by Yu Dian on December 25, 2025.
 * Finished by Yu Dian on December 28, 2025.
 * LastEditTime: 2025-12-28 15:30:00 
 * FilePath: src/tracker/include/tracker/NormalSpinning_Model_pekf/NormalSpinning_Model_pekf.hpp
 * Copyright (c) 2025 by Yu Dian (Wings of Dream), All rights reserved.
 */

#include "tracker/NormalSpinning_Model_pekf/NormalSpinning_Model_pekf.hpp"

#include <ceres/ceres.h>

namespace rm::tracker
{

// void NormalSpinning_Model_pekf::pushRadiusSample(
//   UnitTracker&              unit_tracker,
//   int                       armor_id,
//   const EKF_PEKF::VectorZ&  z_obs,
//   const EKF_PEKF::VectorX&  xe,
//   const Eigen::Matrix3d&    camera_K,
//   const Eigen::Matrix<double,4,3>& armor_points,
//   const Eigen::Vector<double,5>&   distort_coef,
//   const Eigen::Matrix3d&    cam2odom_rot,
//   const Eigen::Vector3d&    cam2odom_t)
// {
//     auto & samples = unit_tracker.radius_samples;
//     UnitTracker::RadiusSample new_sample;
//     new_sample.armor_id = armor_id;
//     new_sample.xe_updated = xe;
//     new_sample.Z_observation = z_obs;
//     new_sample.camera_k = camera_K;
//     new_sample.armor_points = armor_points;
//     new_sample.distort_coefficient = distort_coef;
//     new_sample.camera2odom_rotation = cam2odom_rot;
//     new_sample.camera2odom_translation = cam2odom_t;
//     samples.push_back(std::move(new_sample));

//     double windows_size = 50;
//     while (samples.size() > windows_size)
//     {
//         samples.pop_front();
//     }
// }


// struct PEKFRadiusCostFunction
// {
//     PEKFRadiusCostFunction(int armor_id, const EKF_PEKF::VectorX& xe_updated,
//                            const EKF_PEKF::VectorZ& Z_observation,
//                           const Eigen::Matrix3d& camera_K,
//                           const Eigen::Matrix<double,4,3>& armor_points,
//                           const Eigen::Vector<double,5>& distort_coef,
//                           const Eigen::Matrix3d& cam2odom_rot,
//                           const Eigen::Vector3d& cam2odom_t)
//                          : armor_id_(armor_id), xe_updated_(xe_updated),
//                            Z_observation_(Z_observation), camera_K_(camera_K), armor_points_(armor_points),
//                            distort_coef_(distort_coef), cam2odom_rot_(cam2odom_rot),
//                            cam2odom_t_(cam2odom_t){}

//     template <typename T>
//     bool operator()(const T* const params, T * residual) const
//     {
//         Eigen::Matrix<T, EKF_PEKF::N_X, 1> x;
//         for(int i = 0; i < EKF_PEKF::N_X; ++ i)
//         {
//             x[i] = T(xe_updated_[i]);
//         }

//         x[EKF_PEKF::Predict::pZ] = params[0];
//         x[EKF_PEKF::Predict::R1] = params[1];
//         x[EKF_PEKF::Predict::R2] = params[2];     
        
//         EKF_PEKF::Measure measure(armor_id_, camera_K_, armor_points_, distort_coef_, cam2odom_rot_, cam2odom_t_);
//         T z_pred[EKF_PEKF::N_Z];
//         measure(x.data(), z_pred);

//         for (int i = 0; i < EKF_PEKF::N_Z; ++ i)
//         {
//             residual[i] = z_pred[i] - T(Z_observation_[i]);
//         }

//         return true;
//     }


//     int armor_id_;
//     EKF_PEKF::VectorX xe_updated_;
//     EKF_PEKF::VectorZ Z_observation_;
//     Eigen::Matrix3d camera_K_;
//     Eigen::Matrix<double,4,3> armor_points_;
//     Eigen::Vector<double,5> distort_coef_;
//     Eigen::Matrix3d cam2odom_rot_;  
//     Eigen::Vector3d cam2odom_t_;
// };

// std::optional<NormalSpinning_Model_pekf::UnitTracker::RadiusVirtualMeasurement> 
// NormalSpinning_Model_pekf::optimizeRadiusVirtualMeasurement(const UnitTracker& unit_tracker)
// {
//     const auto min_samples = this->get_parameter("normal_spinning_model_pekf_min_sample").as_double();
//     if (unit_tracker.radius_samples.size() < min_samples)
//     {
//         return std::nullopt;
//     }

//     size_t pair0_count = 0;
//     size_t pair1_count = 0;

//     for (const auto& sample: unit_tracker.radius_samples)
//     {
//         if (sample.armor_id % 2 == 0)
//         {
//             pair0_count++;
//         }
//         else
//         {
//             pair1_count++;
//         }
//     }

//     if (pair0_count < 2 || pair1_count < 2)
//     {
//         return std::nullopt;
//     }

//     double params[3];
//     if (unit_tracker.has_virtual_measurement)
//     {
//         params[0] = unit_tracker.last_virtual_measurement.pz;
//         params[1] = unit_tracker.last_virtual_measurement.R1;
//         params[2] = unit_tracker.last_virtual_measurement.R2;
//     }
//     else
//     {
//         const auto xe = unit_tracker.ekf_pekf->Xe();
//         params[0] = xe[EKF_PEKF::Predict::pZ];
//         params[1] = xe[EKF_PEKF::Predict::R1];
//         params[2] = xe[EKF_PEKF::Predict::R2];
//     }

//     ceres::Problem problem;
//     for (const auto& sample : unit_tracker.radius_samples)
//     {
//         auto * cost_function = new ceres::AutoDiffCostFunction<PEKFRadiusCostFunction, EKF_PEKF::N_Z, 3>(
//             new PEKFRadiusCostFunction(
//                 sample.armor_id,
//                 sample.xe_updated,
//                 sample.Z_observation,
//                 sample.camera_k,
//                 sample.armor_points,
//                 sample.distort_coefficient,
//                 sample.camera2odom_rotation,
//                 sample.camera2odom_translation
//             )
//         );

//         problem.AddResidualBlock(cost_function, nullptr, params);
//     }
//     const double R_lower_bound = 0.075;
//     const double pZ_lower_bound = 0.01;
//     problem.SetParameterLowerBound(params, 0, pZ_lower_bound);
//     problem.SetParameterLowerBound(params, 1, R_lower_bound);
//     problem.SetParameterLowerBound(params, 2, R_lower_bound);
    
//     ceres::Solver::Options options;
//     options.max_num_iterations = this->get_parameter("normal_spinning_model_pekf_ceres_max_iterations").as_double();
//     options.linear_solver_type = ceres::DENSE_QR;
//     options.minimizer_progress_to_stdout = false;
//     options.num_threads = 1;

//     ceres::Solver::Summary summary;
//     ceres::Solve(options, &problem, &summary);

//     if (!summary.IsSolutionUsable())
//     {
//         return std::nullopt;
//     }

//     if (!std::isfinite(params[0])  ||
//         !std::isfinite(params[1])  ||
//         !std::isfinite(params[2]))
//     {
//         return std::nullopt;
//     }

//     return UnitTracker::RadiusVirtualMeasurement
//     {
//         .pz = params[0],
//         .R1 = params[1],
//         .R2 = params[2]
//     };
// }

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
        unit_tracker.ekf = std::make_shared<EKF>(chi_square_threshold);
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
            unit_tracker.ekf.reset(new EKF(chi_square_threshold));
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
            x0 << position.x, 0.0, position.y, 0.0, position.z, 0.0, 0.1, armor_alpha, 0.0, 0.20, 0.20;
            unit_tracker.last_yaw = armor_alpha;
            if (!unit_tracker.ekf)
            {   
                RCLCPP_WARN(this->get_logger(), "Ekf SharePtr is nullptr, re-create it.");
                unit_tracker.ekf = std::make_shared<EKF>(chi_square_threshold, x0);
            }
            else
            {
                unit_tracker.ekf.reset(new EKF(chi_square_threshold, x0));
            }

            if (!unit_tracker.ekf_pekf)
            {   
                RCLCPP_WARN(this->get_logger(), "EKF_PEKF SharePtr is nullptr, re-create it.");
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

                unit_tracker.ekf->updateQ(dt, {p_sigma_x, p_sigma_y, p_sigma_z, p_sigma_pz, p_sigma_alpha, p_sigma_r});
                unit_tracker.ekf->predict(EKF::Predict(dt));

                unit_tracker.ekf_pekf->updateQ(dt, {p_sigma_x, p_sigma_y, p_sigma_z, p_sigma_pz, p_sigma_alpha, p_sigma_r});
                unit_tracker.ekf_pekf->predict(EKF_PEKF::Predict(dt));
            }

            //Get Tracked Armor;
            autoaim_sys_interfaces::msg::Armor tracked_odom_armor;
            autoaim_sys_interfaces::msg::Armor tracked_camera_armor;
            autoaim_sys_interfaces::msg::Armor other_odom_armor;
            autoaim_sys_interfaces::msg::Armor other_camera_armor;
            int id;
            if(odom_unit.armors.size() == 2)
            {
                double yaw1 = Quaterniond2EulerAngle(odom_unit.armors.at(0).pose.orientation).yaw;
                double yaw2 = Quaterniond2EulerAngle(odom_unit.armors.at(1).pose.orientation).yaw;
                double yaw_diff_1 = std::abs(std_rad(yaw1 - unit_tracker.last_yaw));
                double yaw_diff_2 = std::abs(std_rad(yaw2 - unit_tracker.last_yaw));
                id = (yaw_diff_1 < yaw_diff_2) ? 0 : 1;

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
                    cv_distort_coeffs.at<double>(i, 0) = camera_info_->d.at(i);
                }   

                Eigen::Matrix<double, 4, 2> image_points;
                for (size_t i = 0; i < 4; ++ i)
                {
                    image_points(i, 0) = tracked_camera_armor.armor_angle_points.at(i * 2);
                    image_points(i, 1) = tracked_camera_armor.armor_angle_points.at(i * 2 + 1);
                }
                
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

                int best_armor_id = 0;
                int best_pair_id = 0;
                
                { // PEKF
                    const double k_base = this->get_parameter("normal_spinning_model_pekf_measurement_k_base").as_double();
                    const double k_distance = this->get_parameter("normal_spinning_model_pekf_measurement_k_distance").as_double();
                    const double k_angle = this->get_parameter("normal_spinning_model_pekf_measurement_k_angle").as_double();
        
                    const double k_x = this->get_parameter("normal_spinning_model_pekf_measurement_k_x").as_double();
                    const double k_y = this->get_parameter("normal_spinning_model_pekf_measurement_k_y").as_double();
                    const double k_theta = this->get_parameter("normal_spinning_model_pekf_measurement_k_theta").as_double();
                    const double k_height = this->get_parameter("normal_spinning_model_pekf_measurement_k_height").as_double();
                    const double k = this->get_parameter("normal_spinning_model_pekf_measurement_k").as_double();
                    const double r_uv_at_1m = this->get_parameter("normal_spinning_model_pekf_measurement_r_uv_at_1m").as_double();
                    const double r_uv_min = this->get_parameter("normal_spinning_model_pekf_measurement_r_uv_min").as_double();
    
                    double distance = dist3D(tracked_odom_armor.pose.position, Eigen::Vector3d{0, 0, 0});
                    
                    unit_tracker.ekf_pekf->updateR({r_uv_at_1m, r_uv_min}, distance);

                    EKF_PEKF::VectorZ Z;
                    for (size_t i = 0; i < 4; ++ i)
                    {
                        Z(EKF_PEKF::Measure::u1 + i * 2) = undistorted_image_points(i, 0);
                        Z(EKF_PEKF::Measure::v1 + i * 2) = undistorted_image_points(i, 1);
                    }                    
                    
                    best_armor_id = unit_tracker.ekf_pekf->findBestArmorId(Z, camera_K,
                                                                            armor_points,
                                                                            distort_coefficient,
                                                                            camera2odom_rotation,
                                                                            camera2odom_translation);

                    best_pair_id = best_armor_id % 2;
                    unit_tracker.ekf_pekf->updateExtrinsics(camera2odom_rotation, camera2odom_translation);

                    unit_tracker.ekf_pekf->update(
                        EKF_PEKF::Measure(best_armor_id,
                                          camera_K,
                                          armor_points,
                                          distort_coefficient,
                                          camera2odom_rotation,
                                          camera2odom_translation
                                        ),
                        Z);
                }

                { // EKF
                    const auto& rot = camera2odom_transform->transform.rotation;
                    const double m_sigma_r = this->get_parameter("normal_spinning_model_pekf_measurement_sigma_r").as_double();
                    const double m_sigma_theta = this->get_parameter("normal_spinning_model_pekf_measurement_sigma_theta").as_double();
                    const double m_sigma_phi = this->get_parameter("normal_spinning_model_pekf_measurement_sigma_phi").as_double();
                    const double m_sigma_alpha = this->get_parameter("normal_spinning_model_pekf_measurement_sigma_alpha").as_double();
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

                    unit_tracker.ekf->update(EKF::Measure(best_armor_id), Z);

                    //debug
                    {
                        const auto& Xe = unit_tracker.ekf->Xe();
                        debug_msg_.ekf_ss.center_x  = Xe[EKF::Predict::X];
                        debug_msg_.ekf_ss.center_dx = Xe[EKF::Predict::dX];
                        debug_msg_.ekf_ss.center_y  = Xe[EKF::Predict::Y];
                        debug_msg_.ekf_ss.center_dy = Xe[EKF::Predict::dY];
                        debug_msg_.ekf_ss.center_z  = Xe[EKF::Predict::Z];
                        debug_msg_.ekf_ss.center_dz = Xe[EKF::Predict::dZ];
                        debug_msg_.ekf_ss.z1        = Xe[EKF::Predict::Z];
                        debug_msg_.ekf_ss.z2        = Xe[EKF::Predict::Z] + Xe[EKF::Predict::pZ];
                        debug_msg_.ekf_ss.pz        = Xe[EKF::Predict::pZ];
                        debug_msg_.ekf_ss.theta = std_rad(Xe[EKF::Predict::ALPHA]);
                        debug_msg_.ekf_ss.dtheta = Xe[EKF::Predict::dALPHA];
                        debug_msg_.ekf_ss.r1 = Xe[EKF::Predict::R1];
                        debug_msg_.ekf_ss.r2 = Xe[EKF::Predict::R2];
                    }
                }


                
                /* 
                EKF_PEKF::MatrixZZ R0 = unit_tracker.ekf_pekf->getR();
                if (odom_unit.armors.size() == 2)
                {
                    const int other_armor_id = 1 - id;
                    other_camera_armor = camera_unit.armors.at(other_armor_id);
                    other_odom_armor = odom_unit.armors.at(other_armor_id);

                    Eigen::Matrix<double, 4, 3> other_armor_points;
                    for (size_t i = 0; i < other_camera_armor.object_points.size(); ++ i)
                    {
                        other_armor_points(i, 0) = other_camera_armor.object_points.at(i).z / 1e3;
                        other_armor_points(i, 1) = - other_camera_armor.object_points.at(i).x / 1e3;
                        other_armor_points(i, 2) = - other_camera_armor.object_points.at(i).y / 1e3;
                    }

                    Eigen::Matrix<double, 4, 2> other_undistorted_image_points;
                    {
                        std::vector<cv::Point2f> src_points;
                        std::vector<cv::Point2f> dst_points;
                        for (size_t i = 0; i < 4; ++ i)
                        {
                            src_points.emplace_back(
                                static_cast<float>(other_camera_armor.armor_angle_points.at(i * 2)),
                                static_cast<float>(other_camera_armor.armor_angle_points.at(i * 2 + 1))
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
                            other_undistorted_image_points(i, 0) = static_cast<double>(dst_points.at(i).x);
                            other_undistorted_image_points(i, 1) = static_cast<double>(dst_points.at(i).y);
                        }
                    }

                    EKF_PEKF::VectorZ Z_other;
                    for (size_t i = 0; i < 4; ++i)
                    {
                        Z_other(EKF_PEKF::Measure::u1 + i * 2) = other_undistorted_image_points(i, 0);
                        Z_other(EKF_PEKF::Measure::v1 + i * 2) = other_undistorted_image_points(i, 1);
                    }

                    double distance2 = dist3D(other_odom_armor.pose.position, Eigen::Vector3d{0, 0, 0});
                    unit_tracker.ekf_pekf->updateR({r_uv_at_1m, r_uv_min}, distance2);
                    EKF_PEKF::MatrixZZ R_other = unit_tracker.ekf_pekf->getR();

                    double yaw_tracked = Quaterniond2EulerAngle(tracked_odom_armor.pose.orientation).yaw;
                    double yaw_other = Quaterniond2EulerAngle(other_odom_armor.pose.orientation).yaw;
                    double yaw_diff = std_rad(yaw_tracked - yaw_other);
                    int best_armor_id_for_other = (yaw_diff > 0) ? (best_armor_id + 1) % 4
                                                                 : (best_armor_id + 3) % 4;

                    unit_tracker.ekf_pekf->updateDual(
                        EKF_PEKF::Measure(best_armor_id,
                                         camera_K,
                                         armor_points,
                                         distort_coefficient,
                                         camera2odom_rotation,
                                         camera2odom_translation),
                        EKF_PEKF::Measure(best_armor_id_for_other,
                                         camera_K,
                                         other_armor_points,
                                         distort_coefficient,
                                         camera2odom_rotation,
                                         camera2odom_translation),
                        Z, Z_other,
                        R0, R_other
                    );
                }
                else 
                {
                }
                */
                
                /*
                const auto xe_after = unit_tracker.ekf_pekf->Xe();
                pushRadiusSample(unit_tracker,
                                 best_armor_id,
                                 Z,
                                 xe_after,
                                 camera_K,
                                 armor_points,
                                 distort_coefficient,
                                 camera2odom_rotation,
                                 camera2odom_translation);

                ++ unit_tracker.optimize_frame_count;
                const auto optimize_interval = this->get_parameter("normal_spinning_model_pekf_optimize_internal").as_int();
                if (unit_tracker.optimize_frame_count % optimize_interval == 0)
                {
                    auto virtual_measurement_opt = optimizeRadiusVirtualMeasurement(unit_tracker);
                    if (virtual_measurement_opt.has_value())
                    {
                        EKF_PEKF::VectorZV Z_virtual;
                        Z_virtual << virtual_measurement_opt->pz, virtual_measurement_opt->R1, virtual_measurement_opt->R2;
                        EKF_PEKF::MatrixZVZV R_virtual = EKF_PEKF::MatrixZVZV::Identity();
                        unit_tracker.ekf_pekf->updateVirtualMeasure(Z_virtual, R_virtual);
                        unit_tracker.has_virtual_measurement = true;
                        unit_tracker.last_virtual_measurement = virtual_measurement_opt.value();

                    }
                }
                */
                
                

                unit_tracker.switch_count = best_armor_id;
                unit_tracker.last_yaw = std_rad(Quaterniond2EulerAngle(tracked_odom_armor.pose.orientation).yaw);

                //debug
                {
                    auto Xe = unit_tracker.ekf_pekf->Xe();
                    auto X_real = tracked_odom_armor.pose.position.x;
                    auto Y_real = tracked_odom_armor.pose.position.y;

                    const int pair_id = best_armor_id % 2;
                    auto r = (pair_id == 0) ? Xe[EKF_PEKF::Predict::R1] : Xe[EKF_PEKF::Predict::R2];
                    auto z = (pair_id == 0) ? Xe[EKF_PEKF::Predict::Z] : (Xe[EKF_PEKF::Predict::Z]  + Xe[EKF_PEKF::Predict::pZ]);
                    auto theta = std_rad(Xe[EKF_PEKF::Predict::ALPHA]) + M_PI / 2.0 * best_armor_id;

                    double X_estimate = Xe[EKF_PEKF::Predict::X] - r * std::cos(theta);
                    double Y_estimate = Xe[EKF_PEKF::Predict::Y] - r * std::sin(theta);

                    double errX = X_estimate - X_real;
                    
                    double errY = Y_estimate - Y_real;

                    auto errZ = unit_tracker.ekf_pekf->getErrZ();
            
                    double errZ_average = (errZ[0] + errZ[2] + errZ[4] + errZ[6]) / 4.0;
                    debug_msg_.current_pair_id = unit_tracker.switch_count;
                    pub_debug_msg_->publish(debug_msg_);
                }

            }

            // Protect Measure
            {     
                Eigen::Vector3d Xe_normalized;
                Xe_normalized
                    << unit_tracker.ekf_pekf->Xe()[EKF_PEKF::Predict::X], unit_tracker.ekf_pekf->Xe()[EKF_PEKF::Predict::Y], unit_tracker.ekf_pekf->Xe()[EKF_PEKF::Predict::Z];
            
                double center_distance = Xe_normalized.norm();
            
                if (center_distance < 0.6)
                {
                    RCLCPP_WARN(this->get_logger(), "Center distance is too small(%lf), protect.", center_distance);
                    const auto Xe_protected = 0.6 * Xe_normalized;

                    EKF_PEKF::VectorX Xe_protected_full = unit_tracker.ekf_pekf->Xe();
                    Xe_protected_full[EKF_PEKF::Predict::X] = Xe_protected(0);
                    Xe_protected_full[EKF_PEKF::Predict::Y] = Xe_protected(1);
                    Xe_protected_full[EKF_PEKF::Predict::Z] = Xe_protected(2);

                    unit_tracker.ekf_pekf->updateVirtual(Xe_protected_full);
                }
                
                const double r_protected = 0.0675;
                const double unit_r1 = unit_tracker.ekf_pekf->Xe()[EKF_PEKF::Predict::R1];
                const double unit_r2 = unit_tracker.ekf_pekf->Xe()[EKF_PEKF::Predict::R2];

                // if (unit_r1 < 0.0675 || unit_r2 < 0.0675)
                // {
                //     EKF_PEKF::VectorX Xe_protected_full = unit_tracker.ekf_pekf->Xe();
                //     if (unit_r1 < 0.0675)
                //     {
                //         Xe_protected_full[EKF_PEKF::Predict::R1] = r_protected;
                //         RCLCPP_WARN(this->get_logger(), "Unit r1 is too small(%lf), protect.", unit_r1);
                //     }
                //     if (unit_r2 < 0.0675)
                //     {
                //         Xe_protected_full[EKF_PEKF::Predict::R2] = r_protected;
                //         RCLCPP_WARN(this->get_logger(), "Unit r2 is too small(%lf), protect.", unit_r2);
                //     }

                //     unit_tracker.ekf_pekf->updateVirtual(Xe_protected_full);
                // }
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
    // autoaim_sys_interfaces::msg::
    // tracked_units_msg.header = odom_units->header;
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
