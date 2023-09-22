/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-09-16 13:44:06
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-22 22:08:34
 * @FilePath: /Sentry_AutoSystem/src/test_package/include/test_package/test_pub_node.hpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */
#ifndef SRC_TEST_PACKAGE_INCLUDE_TEST_PACKAGE_TEST_PUB_NODE_HPP_
#define SRC_TEST_PACKAGE_INCLUDE_TEST_PACKAGE_TEST_PUB_NODE_HPP_

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <deque>
#if __cplusplus >= 201103L
#include <chrono>  //NOLINT
#endif
#include <functional>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include "autoaim_sys_interfaces/msg/armors.hpp"

class TestNode : public rclcpp::Node
{
 private:
        rclcpp::Publisher<autoaim_sys_interfaces::msg::Armors>::SharedPtr pub_armors_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_stamp;
        rclcpp::TimerBase::SharedPtr timer_1;
        rclcpp::TimerBase::SharedPtr timer_2;
 public:
        TestNode();
        void callBack1();
        void callBack2();
};


#endif  // SRC_TEST_PACKAGE_INCLUDE_TEST_PACKAGE_TEST_PUB_NODE_HPP_
