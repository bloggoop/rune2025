/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-09-16 13:41:41
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-22 22:56:10
 * @FilePath: /Sentry_AutoSystem/src/test_package/src/test_pub_node.cpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */
#include "test_package/test_pub_node.hpp"

using std::chrono::operator""ms;
TestNode::TestNode() : Node("test_pub")
{
  pub_armors_ = this->create_publisher<autoaim_sys_interfaces::msg::Armors>("/autoaim/armors", rclcpp::SensorDataQoS());
  pub_pose_stamp = this->create_publisher<geometry_msgs::msg::PoseStamped>("/serial/PT_pose", rclcpp::SensorDataQoS());
  timer_1 = this->create_wall_timer(20ms, std::bind(&TestNode::callBack1, this));
  timer_2 = this->create_wall_timer(2ms, std::bind(&TestNode::callBack2, this));
}

void TestNode::callBack1()
{
  autoaim_sys_interfaces::msg::Armor armor;
  autoaim_sys_interfaces::msg::Armors armors;

  armor.pose.position.x = 1 + (rand() % 10) * 0.01;  //NOLINT
  armor.pose.position.y = 5 + (rand() % 10) * 0.01;  //NOLINT
  armor.pose.position.z = 1 + (rand() % 10) * 0.01;  //NOLINT
  armor.pose.orientation.x = 0;
  armor.pose.orientation.y = 0;
  armor.pose.orientation.z = 0;
  armor.pose.orientation.w = 1;
  armors.header.stamp = this->now();
  armors.armors.push_back(armor);
  // rclcpp::sleep_for(std::chrono::milliseconds(4));
  pub_armors_->publish(armors);
  // RCLCPP_INFO(this->get_logger(), "position x: %lf, y: %lf, z: %lf", armor.pose.position.x, armor.pose.position.y, armor.pose.position.z);
  // RCLCPP_INFO(this->get_logger(), "orientation x: %lf, y: %lf, z: %lf, w: %lf", armor.pose.orientation.x, armor.pose.orientation.y, armor.pose.orientation.z, armor.pose.orientation.w);
  // RCLCPP_INFO(this->get_logger(), "armors stamp: %d", armors.header.stamp.sec);
}

void TestNode::callBack2()
{
  geometry_msgs::msg::PoseStamped pose_stamped;
  pose_stamped.header.stamp = this->now();
  pose_stamped.pose.position.x = 0;
  pose_stamped.pose.position.y = 0;
  pose_stamped.pose.position.z = 0;
  pose_stamped.pose.orientation.x = 0;
  pose_stamped.pose.orientation.y = 0;
  pose_stamped.pose.orientation.z = 0;
  pose_stamped.pose.orientation.w = 1;
  pub_pose_stamp->publish(pose_stamped);
  // RCLCPP_INFO(this->get_logger(), "PT position x: %lf, y: %lf, z: %lf", pose_stamped.pose.position.x, pose_stamped.pose.position.y, pose_stamped.pose.position.z);
  // RCLCPP_INFO(this->get_logger(), "PT orientation x: %lf, y: %lf, z: %lf, w: %lf", pose_stamped.pose.orientation.x, pose_stamped.pose.orientation.y, pose_stamped.pose.orientation.z, pose_stamped.pose.orientation.w);
  // RCLCPP_INFO(this->get_logger(), "PT stamp: %d.%d", pose_stamped.header.stamp.sec, pose_stamped.header.stamp.nanosec);
}


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TestNode>());
  rclcpp::shutdown();
  return 0;
}
