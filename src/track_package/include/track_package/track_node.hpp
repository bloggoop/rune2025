/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-09-04 13:51:58
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-22 21:56:53
 * @FilePath: /Sentry_AutoSystem/src/track_package/include/track_package/track_node.hpp
 * @Description: Track target.
 * 
 * Copyright (c) 2023 by Zheng Junzhe and Liao Yufei, All Rights Reserved. 
 */
#ifndef SRC_TRACK_PACKAGE_INCLUDE_TRACK_PACKAGE_TRACK_NODE_HPP_
#define SRC_TRACK_PACKAGE_INCLUDE_TRACK_PACKAGE_TRACK_NODE_HPP_


#include <tf2/convert.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <deque>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include "autoaim_sys_interfaces/msg/armors.hpp"
#include "track_package/Gimbal_Aiming_Model.hpp"

namespace rm
{
class TrackNode : public rclcpp::Node
{
 private:
    rclcpp::Subscription<autoaim_sys_interfaces::msg::Armors>::SharedPtr sub_armors_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_dt_;
    GimbalAimModel autoaim_model;

    rclcpp::Time last_KLF_stamp = this->now();

    std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf2_transform_listener_;

    std::array<double, 3> last_position = {0, 0, 0};
    std::array<double, 3> last_orientation = {0, 0, 0};
 public:
    explicit TrackNode(const rclcpp::NodeOptions & options);
    ~TrackNode();
    void armorsCallback(const autoaim_sys_interfaces::msg::Armors::ConstSharedPtr &armors);
    void poseGetCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &PT_pose);
};
}  // namespace rm


#endif  // SRC_TRACK_PACKAGE_INCLUDE_TRACK_PACKAGE_TRACK_NODE_HPP_
