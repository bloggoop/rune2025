#include <iostream>
#include <vector>
#include <queue>
#include <cmath>
#include <stdio.h>

#include <fstream>
#include <memory>
#include <string>
#include <filesystem>

#include <rclcpp/rclcpp.hpp>
#include "autoaim_sys_interfaces/msg/unit.hpp"
#include "autoaim_sys_interfaces/msg/armor.hpp"
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

//msg sync 
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
namespace rm
{
namespace tools
{
class Data2CSV : public rclcpp::Node
{
private:
    using UnitsMsg = autoaim_sys_interfaces::msg::Units;
    // using ImuMsg = sensor_msgs::msg::Imu;
    using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<UnitsMsg, UnitsMsg, geometry_msgs::msg::TransformStamped>;
    std::fstream csv_file_;

    inline std::array<double, 3> Quaterniond2EulerAngle(const geometry_msgs::msg::Quaternion& q)
    {
        // Get armor yaw
        tf2::Quaternion tf_q;
        tf2::fromMsg(q, tf_q);
        double roll, pitch, yaw;
        tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
        return {roll, pitch, yaw};
    }

    // 转换为[-PI,PI] 　单位:弧度制
    static inline double std_rad(double angle)
    {
        const double result = fmod(angle + M_PI, 2.0 * M_PI);
        if (result <= 0.0) return result + M_PI;
        return result - M_PI;
    }

public:
    message_filters::Subscriber<UnitsMsg> camera_units_sub_{};
    message_filters::Subscriber<UnitsMsg> odom_units_sub_{};
    message_filters::Subscriber<geometry_msgs::msg::TransformStamped> camera2odom_sub_{};
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_{};

    explicit Data2CSV(const rclcpp::NodeOptions& options)
    : Node("Data2CSV", options)
    {
        RCLCPP_INFO(get_logger(), "Data2csv Node started...");
        this->declare_parameter<std::string>("save_path", "infantry_data_20251222.csv");
        //CSV saving path's name convention: Robot_Data_YYYYMMDD.csv
        this->declare_parameter<std::string>("sub_camera_units_topic_name", "/recognition_package/autoaim/camera/units");
        this->declare_parameter<std::string>("sub_odom_units_topic_name", "/autoaim/odom/units");
        this->declare_parameter<std::string>("sub_camera_2_odom_topic", "/autoaim/transform/camera2odom");

        std::string save_path;
        std::string topic_name_camera_units;
        std::string topic_name_odom_units;
        std::string topic_name_camera2odom;

        this->get_parameter("save_path", save_path);
        this->get_parameter("sub_camera_units_topic_name", topic_name_camera_units);
        this->get_parameter("sub_odom_units_topic_name", topic_name_odom_units);
        this->get_parameter("sub_camera_2_odom_topic", topic_name_camera2odom);
        csv_file_.open(save_path, std::ios::out | std::ios::trunc);

        if (!csv_file_.is_open())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open files: %s", save_path.c_str());
            return;
        }

        RCLCPP_INFO(get_logger(), "Start Recording datas to: %s", save_path.c_str());

        csv_file_ << "timestamp,"
                      "unit_idx,"
                      "armor_label,"
                      "translation_x,"
                      "translation_y,"
                      "translation_z,"
                      "rotation_x,"
                      "rotation_y,"
                      "rotation_z,"
                      "rotation_w,"
                      "p1x,"
                      "p1y,"
                      "p2x,"
                      "p2y,"
                      "p3x,"
                      "p3y,"
                      "p4x,"
                      "p4y,"
                      "yaw,"
                      "armor_X,"
                      "armor_Y,"
                      "armor_Z,"
                      "\n";
        // RCLCPP_INFO(get_logger(), "1");
        // sub_odom_units_ = create_subscription<autoaim_sys_interfaces::msg::Units>(
        //     topic_name_odom_units,
        //     10,
        //     std::bind(&Data2CSV::topicCallBack, this, std::placeholders::_1));
        // sub_camera2odom_ = create_subscription<geometry_msgs::msg::TransformStamped>(
        //     topic_name_camera2odom,
        //     10,
        //     std::bind(&Data2CSV::topicCallBack, this, std::placeholders::_1));
        camera_units_sub_.subscribe(this, topic_name_camera_units);
        odom_units_sub_.subscribe(this, topic_name_odom_units);
        camera2odom_sub_.subscribe(this, topic_name_camera2odom);
        sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), camera_units_sub_, odom_units_sub_, camera2odom_sub_);
        sync_->registerCallback(&Data2CSV::topicCallBack, this);
    
        
        RCLCPP_INFO(get_logger(), "Sync initialized.");
    }

    ~Data2CSV()
    {
        if (csv_file_.is_open())
        {
            csv_file_.close();
            RCLCPP_INFO(this->get_logger(), "CSV file is closed...");
        }
    }

    void topicCallBack(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units,
                       const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& odom_units,
                       const geometry_msgs::msg::TransformStamped::ConstSharedPtr& camera2odom)
    {
        if (!csv_file_.is_open())
        {
            return;
        }

        long long sec = camera_units->header.stamp.sec;
        long long nanosec = camera_units->header.stamp.nanosec;

            std::vector<double> camera2odom_translation = {
                camera2odom->transform.translation.x,
                camera2odom->transform.translation.y,
                camera2odom->transform.translation.z
            };

            std::vector<double> camera2odom_quartinian = {
                camera2odom->transform.rotation.x,
                camera2odom->transform.rotation.y,
                camera2odom->transform.rotation.z,
                camera2odom->transform.rotation.w
            };

        for (size_t unit_id = 0; unit_id < camera_units->units.size(); ++ unit_id)
        {
            const auto& camera_unit = camera_units->units.at(unit_id);

            if (camera_unit.armors.empty())
            {
                RCLCPP_WARN(this->get_logger(), "No armors detected in unit %zu", unit_id);
                continue;
            };
        
            for (const auto& armor : camera_unit.armors)
            
            {
                csv_file_ << (long long) (sec * 1e9 + nanosec) << ", "
                          << unit_id << ", "
                          << armor.label << ", "
                          << camera2odom_translation[0] << ", "
                          << camera2odom_translation[1] << ", "
                          << camera2odom_translation[2] << ", "
                          << camera2odom_quartinian[0] << ", "
                          << camera2odom_quartinian[1] << ", "
                          << camera2odom_quartinian[2] << ", "
                          << camera2odom_quartinian[3] << ", ";
                std::clog << "Recorded data for unit " << unit_id << ", armor " << armor.label << "camera2odom " << camera2odom->transform.translation.x << std::endl;
                for (size_t point_id = 0; point_id < armor.armor_angle_points.size(); ++ point_id)
                {   
                    if(armor.armor_angle_points.empty())
                    {
                        RCLCPP_WARN(this->get_logger(), "No armor angle points detected in armor %s", armor.label.c_str());
                        continue;
                    }
                    const auto& point = armor.armor_angle_points.at(point_id);
                    csv_file_ << point;
                    csv_file_ << ", ";
                }
            
                // csv_file_ << "\n";
            }
            
            const auto& odom_unit = odom_units->units.at(unit_id).armors.at(0);
            const auto& [roll, pitch, yaw] = Quaterniond2EulerAngle(odom_unit.pose.orientation);
            // const auto& x = camera_armor.pose.position;

            csv_file_ << std_rad(yaw);
            csv_file_ << ", ";
            csv_file_ << odom_unit.pose.position.x << ", "
                      << odom_unit.pose.position.y << ", "
                      << odom_unit.pose.position.z << ", ";
            csv_file_ << "\n";
        }
        
    }

};
}
}
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm::tools::Data2CSV);
