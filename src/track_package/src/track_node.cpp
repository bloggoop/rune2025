/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-09-04 13:36:18
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-14 00:26:15
 * @FilePath: /Sentry_AutoSystem/src/track_package/src/track_node.cpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Zheng Junzhe and Liao Yufei, All Rights Reserved. 
 */
#include "track_package/track_node.hpp"

namespace rm
{
  TrackNode::TrackNode() : Node("track_node"),
                           autoaim_model([this](){ return this->now().nanoseconds(); }),
                           PT_pose_deque(100)
  {
    RCLCPP_INFO(this->get_logger(), "Track start...");
    sub_armors_ = this->create_subscription<autoaim_sys_interfaces::msg::Armors>("/autoaim/armors",
                                                                                 rclcpp::SensorDataQoS(),
                                                                                 std::bind(&TrackNode::armorsCallback, this, std::placeholders::_1)); // Create a subscriber to receive armors messages.)
    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("/serial/expect_PT_pose",
                                                                           rclcpp::SensorDataQoS(),
                                                                           std::bind(&TrackNode::poseGetCallback, this, std::placeholders::_1));
    pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/serial/PT_pose", rclcpp::SensorDataQoS());
    // exit(100);    
    // abort();    
  }

  TrackNode::~TrackNode()
  {
    
  }

  void TrackNode::armorsCallback(const autoaim_sys_interfaces::msg::Armors::ConstSharedPtr &armors)
  {
    for (const auto & armor : armors->armors)
    {
      
    }

    
  }

  void TrackNode::poseGetCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &PT_pose)
  {
    if (true == PT_pose_deque.empty())
    {
      RCLCPP_WARN(this->get_logger(), "The PT_pose_deque is empty");
    }
    
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.set__header(PT_pose->header);
    pose_stamped.set__pose(PT_pose->pose);

    PT_pose_deque.pop_back();
    PT_pose_deque.push_front(pose_stamped);
  }
} // namespace rm



int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::spin(std::make_shared<rm::TrackNode>());

  rclcpp::shutdown();

  return 0;
}
