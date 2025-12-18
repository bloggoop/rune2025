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

namespace rm
{
namespace tools
{
class Data2CSV : public rclcpp::Node
{
private:
    rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr sub_odom_units_;
    std::fstream csv_file_;
public:
    explicit Data2CSV(const rclcpp::NodeOptions& options)
    : Node("Data2CSV", options)
    {
        RCLCPP_INFO(get_logger(), "Data2csv Node started...");
        this->declare_parameter<std::string>("save_path", "robotID_data_date.csv");
        this->declare_parameter<std::string>("sub_odom_units_topic_name", "/autoaim/odom/units");

        std::string save_path;
        std::string topic_name;

        this->get_parameter("save_path", save_path);
        this->get_parameter("sub_odom_units_topic_name", topic_name);

        csv_file_.open(save_path, std::ios::out | std::ios::trunc);

        if (!csv_file_.is_open())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open files: %s", save_path.c_str());
            return;
        }

        RCLCPP_INFO(get_logger(), "Start Recording datas to: %s", save_path.c_str());
        
        csv_file_ << "time_stamp, data1";
        // RCLCPP_INFO(get_logger(), "1");
        sub_odom_units_ = create_subscription<autoaim_sys_interfaces::msg::Units>(
            topic_name,
            10,
            std::bind(&Data2CSV::topicCallBack, this, std::placeholders::_1));
        
    }

    ~Data2CSV()
    {
        if (csv_file_.is_open())
        {
            csv_file_.close();
            RCLCPP_INFO(this->get_logger(), "CSV file is closed...");
        }
    }

    void topicCallBack(const autoaim_sys_interfaces::msg::Units::SharedPtr camera_units)
    {
        if (!csv_file_.is_open())
        {
            return;
        }

        for (size_t unit_id = 0; unit_id < camera_units->units.size(); ++ unit_id)
        {
            const auto& camera_unit = camera_units->units.at(unit_id);

            if (camera_unit.armors.empty()) continue;

            for (const auto & armor : camera_unit.armors)
            {
                // RCLCPP_INFO(get_logger(), "unit: %f, camera points[%f, %f, %f, %f], time_stamp:%f",
                //             unit_id, armor.armor_angle_points[0],armor.armor_angle_points[1],
                //             armor.armor_angle_points[2],armor.armor_angle_points[3],
                //             camera_units->header.stamp.sec + camera_units->header.stamp.nanosec * 1e-9);

                std::clog << armor.armor_angle_points.size();
                
                csv_file_ << camera_units->header.stamp.sec + camera_units->header.stamp.nanosec * 1e-9 << ","
                        //   << armor.armor_angle_points[0] << ","
                        //   << armor.armor_angle_points[1] << ","
                        //   << armor.armor_angle_points[2] << ","
                        //   << armor.armor_angle_points[3] << "\n";
                           << armor.pose.position.x;
            }

            
        }
    }

};
}
}
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm::tools::Data2CSV);
