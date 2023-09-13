/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-09-04 13:51:58
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-14 00:14:37
 * @FilePath: /Sentry_AutoSystem/src/track_package/include/track_package/track_node.hpp
 * @Description: Track target.
 * 
 * Copyright (c) 2023 by Zheng Junzhe and Liao Yufei, All Rights Reserved. 
 */
#ifndef TRACK_NODE_HPP_
#define TRACK_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "autoaim_sys_interfaces/msg/armors.hpp"
#include "track_package/Gimbal_Aiming_Model.hpp"

#include <deque>


namespace rm
{
    class TrackNode : public rclcpp::Node
    {
    private:
        rclcpp::Subscription<autoaim_sys_interfaces::msg::Armors>::SharedPtr sub_armors_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_; 
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
        GimbalAimModel autoaim_model;

        std::deque<geometry_msgs::msg::PoseStamped> PT_pose_deque;
    public:
        TrackNode(/* args */);
        ~TrackNode();
        void armorsCallback(const autoaim_sys_interfaces::msg::Armors::ConstSharedPtr &armors);
        void poseGetCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &PT_pose);
    };
    
    
} // namespace rm



#endif