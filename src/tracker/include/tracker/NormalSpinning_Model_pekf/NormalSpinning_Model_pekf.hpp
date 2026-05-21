/*
 * File: NormalSpinning_Model_pekf.hpp
 * Created by Yu Dian on December 25, 2025.
 * Finished by Yu Dian on December 27, 2025.
 * Copyright (c) 2025 by Yu Dian (Wings of Dream), All rights reserved.
 */

#ifndef TRACKER_NORMAL_SPINNING_MODEL_PEKF_HPP_
#define TRACKER_NORMAL_SPINNING_MODEL_PEKF_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

// C++
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <unordered_map>
#include <algorithm>
#include <ranges>
#include <queue>
#include <chrono>
#include <random>
#include <optional>

//Opencv
#include <opencv2/opencv.hpp>
// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

//OPencv
#include <opencv2/opencv.hpp>

// ROS2 .h
#include <rclcpp/rclcpp.hpp>
#include <message_filters/subscriber.h>
#include <tf2/convert.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

//ROS2 .msg
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"
#include "autoaim_sys_interfaces/msg/normal_spinning_tracker_debug.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include <sensor_msgs/msg/camera_info.hpp>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

// AdaptiveEKF
#include "tracker/NormalSpinning_Model_pekf/EKF_PEKF.hpp"
#include "tracker/NormalSpinning_Model/EKF.hpp"

namespace rm
{
namespace tracker
{
class NormalSpinning_Model_pekf : public rclcpp::Node
{
private:
    enum class TargetStatus
    {
        LOST,
        TRACK
    };

    struct UnitTracker
    {   
        struct RadiusSample
        {
            int armor_id = 0;
            EKF_PEKF::VectorX xe_updated    = EKF_PEKF::VectorX::Zero();
            EKF_PEKF::VectorZ Z_observation = EKF_PEKF::VectorZ::Zero();
            Eigen::Matrix3d camera_k;
            Eigen::Matrix<double, 4, 3> armor_points;
            Eigen::Vector<double, 5> distort_coefficient;
            Eigen::Matrix3d camera2odom_rotation;
            Eigen::Vector3d camera2odom_translation;
        };

        struct RadiusVirtualMeasurement
        {
            double pz = 0.0;
            double R1 = 0.0;
            double R2 = 0.0;
        };

        rclcpp::Time       stamp;
        TargetStatus       target_status = TargetStatus::LOST;
        std::string        unit_type;
        std::string        armor_size;
        std::string        armor_label;
        EKFSharePtr        ekf;
        EKF_PEKFSharePtr   ekf_pekf;
        double             last_yaw = 0;
        size_t             switch_count = 0;
        size_t             error_armor_count = 0;
        size_t             chi_square_error_count = 0;

        std::deque<RadiusSample> radius_samples;
        size_t optimize_frame_count = 0;
        bool has_virtual_measurement = false;
        RadiusVirtualMeasurement last_virtual_measurement;
    };
    std::array<UnitTracker, 8> unit_trackers_;

    struct EulerAngle
    {
        double roll;
        double pitch;
        double yaw;
    };

    const std::unordered_map<std::string, int> label_2_index_ =
    {
        {"One",     0},
        {"Two",     1},
        {"Three",   2},
        {"Four",    3},
        {"Five",    4},
        {"Outpost", 5},
        {"Sentry",  6},
        {"Base",    7},
    };

    bool debug_ = false;

    // Set topic names
    std::string PubOdomUnits_topicname_        = "/tracker/normal_spinning_model_pekf/odom_units";
    std::string PubOdomTrackedUnits_topicname_ = "/tracker/normal_spinning_model_pekf/odom_tracked_units";

    std::string SubCameraInfo_topicname_ = "/camera/front/camera_info";
    std::string SubRecognition_camera_topicname_ = "/recognition_package/autoaim/camera/units";
    std::string SubCamera2Odom_topicname_ = "/autoaim/transform/camera2odom";
    std::string SubOdomUnits_topicname_   = "/autoaim/odom/units";

    // Sync
    using UnitsMsg = autoaim_sys_interfaces::msg::Units;
    message_filters::Subscriber<UnitsMsg> recognition_units_sub_{};
    message_filters::Subscriber<UnitsMsg> odom_units_sub_{};
    message_filters::Subscriber<sensor_msgs::msg::CameraInfo> camera_info_sub_{};
    message_filters::Subscriber<geometry_msgs::msg::TransformStamped> camera2odom_sub_{};    
    using SyncPolicy =
        message_filters::sync_policies::ApproximateTime<UnitsMsg, UnitsMsg, sensor_msgs::msg::CameraInfo, geometry_msgs::msg::TransformStamped>;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_{};

    // Subscriber
    rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr recognition_units_sub_topic;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_topic;

    // Publisher
    rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr        pub_odom_units_;
    rclcpp::Publisher<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr pub_odom_tracked_units_;

    // Debug Publisher
    rclcpp::Publisher<autoaim_sys_interfaces::msg::NormalSpinningTrackerDebug>::SharedPtr pub_debug_msg_;
    autoaim_sys_interfaces::msg::NormalSpinningTrackerDebug debug_msg_;

public:
    explicit NormalSpinning_Model_pekf(const rclcpp::NodeOptions & options);
    ~NormalSpinning_Model_pekf() = default;

    void unitsCallback
    (const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units, 
     const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& odom_units,
     const sensor_msgs::msg::CameraInfo::ConstSharedPtr& camera_info,
     const geometry_msgs::msg::TransformStamped::ConstSharedPtr& camera2odom_transform);

    inline EulerAngle Quaterniond2EulerAngle(const geometry_msgs::msg::Quaternion& q)
    {
        // Get armor yaw
        tf2::Quaternion tf_q;
        tf2::fromMsg(q, tf_q);
        double roll, pitch, yaw;
        tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
        return {roll, pitch, yaw};
    }

    //transferm angle to [-pi, pi] Unit: radian
    static inline double std_rad(double angle)
    {
        const double result = fmod(angle + M_PI, 2.0 * M_PI);
        if (result <= 0.0) return result + M_PI;
        return result - M_PI;
    }

    /**
     * @brief: declare parameters from ROS2 parameter server
     */
    void declareParams();
    /**
     * @brief: update parameters from ROS2 parameter server
     */
    void paramsUpdater();
    /**
     * @brief: check parameters from ROS2 parameter server
     */
    void checkParams();

    void resetTracker(UnitTracker& unit_tracker, double chi_square_threshold, const EKF_PEKF::VectorX& x0 = EKF_PEKF::VectorX::Zero());
    
    void pushRadiusSample(UnitTracker&              unit_tracker,
                          int                       armor_id,
                          const EKF_PEKF::VectorZ&  z_obs,
                          const EKF_PEKF::VectorX&  xe,
                          const Eigen::Matrix3d&    camera_K,
                          const Eigen::Matrix<double,4,3>& armor_points,
                          const Eigen::Vector<double,5>&   distort_coef,
                          const Eigen::Matrix3d&    cam2odom_rot,
                          const Eigen::Vector3d&    cam2odom_t);

    std::optional<UnitTracker::RadiusVirtualMeasurement> optimizeRadiusVirtualMeasurement(const UnitTracker& unit_tracker);
    /**
     * @brief: calculate square of given parameter
     */
    template<typename T>
    constexpr inline double square(const T& t) const
    {
        return t * t;
    }

    /**
     * @brief calculate the Euclidean distance between two 2D points
     * 
     * @tparam T Point coordinate type
     * @param t1 First 2D point
     * @param t2 Second 2D point
     * @return double Euclidean distance between the two points
     */

    template<typename T>
    requires requires (T &t)
    {t.x; t.y;}
    constexpr inline double
    distance2D(const T& t1, const T& t2) const
    {
        return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y));
    }

     /**
      * @brief calculate the Euclidean distance between two 3D points
      * 
      * @tparam T Point coordinate type
      * @param t1 First 3D point
      * @param t2 Second 3D point
      * @return double Euclidean distance between the two points
      */

    template<typename T>
    requires requires (T &t)
    {t.x; t.y; t.z;}
    constexpr inline double
    distance3D(const T& t1, const T& t2) const
    {
        return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y) + square(t1.z - t2.z));
    }
      
    /**
     * @brief calculate the Euclidean distance between two 3D points
     *
     * @tparam T Point type
     * @param t1 First 3D point
     * @param t2 Second 3D point
     * @return double Euclidean distance between the two points
     */
    template <typename A, typename B>
    requires requires(A& a, B& b)
    { a.x; a.y; a.z; b.x(); b.y(); b.z();}
    constexpr inline double
    dist3D(const A& a, const B& b) const
    {
        return std::sqrt(square(a.x - b.x()) + square(a.y - b.y()) + square(a.z - b.z()));
    }

    /**
     * @brief calculate the Euclidean distance between two 3D points
     *
     * @tparam T Point type
     * @param t1 First 3D point
     * @param t2 Second 3D point
     * @return double Euclidean distance between the two points
     */
    template <typename A, typename B>
    requires requires(A& a, B& b)
    { a.x(); a.y(); a.z(); b.x(); b.y(); b.z();}
    constexpr inline double
    dist3D(const A& a, const B& b) const
    {
        return std::sqrt(square(a.x() - b.x()) + square(a.y() - b.y()) + square(a.z() - b.z()));
    }
    
};
}
}
#endif // TRACKER_NORMALSPINNING_MODEL_PEKF_EKF_PEKF_HPP_