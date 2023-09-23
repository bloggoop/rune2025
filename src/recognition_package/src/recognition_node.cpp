/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 20:39:41
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-24 06:21:11
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/recognition_node.cpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */
#include "recognition_package/recognition_node.hpp"

namespace rm
{
RecognitionNode::RecognitionNode() : Node("recognition_node")
{
  RCLCPP_INFO(this->get_logger(), "Recognition node start...");

  // Create a subscriber to receive image messages.
  sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(SUB_IMAGE_TOPIC,
                                                                  rclcpp::SensorDataQoS(),
                                                                  std::bind(&RecognitionNode::imageCallback, this, std::placeholders::_1));
  // Create a subscriber to receive camera_info messages.
  sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(SUB_CAMERA_INFO_TOPIC,
                                                                              rclcpp::SensorDataQoS(),
                                                                              std::bind(&RecognitionNode::cameraInfoCallback, this, std::placeholders::_1));
  // Create a publisher to publish armors messages.
  pub_armors_ = this->create_publisher<autoaim_sys_interfaces::msg::Armors>(PUB_ARMORS_TOPIC,
                                                                            rclcpp::SensorDataQoS());
}
RecognitionNode::~RecognitionNode()
{
}

Status RecognitionNode::detect(const cv::Mat &src_img, std::vector<Armor> &armors)
{
  if (Status::OK != pretreat(src_img, binary_img))
  {
    RCLCPP_ERROR(this->get_logger(), "pretreat error!");
    return Status::ERROR;
  }
  std::vector<LightBar> lightbars;
  if (Status::OK != findLightbar(binary_img, lightbars))
  {
    RCLCPP_ERROR(this->get_logger(), "findLightbar error!");
    return Status::ERROR;
  }
  
  if (true == lightbars.empty())
  {
    RCLCPP_WARN(this->get_logger(), "The lightbars is empty");
  }
  std::vector<LightBarCouple> lightbar_couples;
  if (Status::OK != matchLightbarCouple(lightbars, lightbar_couples))
  {
    RCLCPP_ERROR(this->get_logger(), "matchLightbarCouple error!");
    return Status::ERROR;
  }

  if (true == lightbar_couples.empty())
  {
    RCLCPP_WARN(this->get_logger(), "The lightbar couples is empty");
  }
  if (Status::OK != getArmor(lightbar_couples, armors))
  {
    RCLCPP_ERROR(this->get_logger(), "getArmor error!");
    return Status::ERROR;
  }
  return Status::OK;
}

void RecognitionNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg)
{
  // Convert ROS2 Image message to cv::Mat
  const cv::Mat image_src = cv_bridge::toCvShare(image_msg, "rgb8")->image;

  // debug
  cv::imshow("image", image_src);
  cv::waitKey(1);

  if (true == image_src.empty())
  {
    RCLCPP_ERROR(this->get_logger(), "image is empty!");
    return;
  }

  std::vector<rm::Armor> armors = {};
  if (Status::OK != detect(image_src, armors))
  {
    RCLCPP_INFO(this->get_logger(), "detect error!");
  }
  if (armors.empty())
  {
    RCLCPP_ERROR(this->get_logger(), "No armor!");
    return;
  }

  // Publish armors
  autoaim_sys_interfaces::msg::Armors armors_msg;
  autoaim_sys_interfaces::msg::Armor armor_msg;
  for (const auto &armor : armors)
  {
    cv::Mat rot_mat;
    cv::Rodrigues(armor.r_vec, rot_mat);

    const tf2::Matrix3x3 tf2_rot_mat(rot_mat.at<double>(0, 0), rot_mat.at<double>(0, 1), rot_mat.at<double>(0, 2),
                                      rot_mat.at<double>(1, 0), rot_mat.at<double>(1, 1), rot_mat.at<double>(1, 2),
                                      rot_mat.at<double>(2, 0), rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2));
    tf2::Quaternion tf2_quaternion;
    tf2_rot_mat.getRotation(tf2_quaternion);

    {
      armor_msg.number = static_cast<int8_t>(armor.armor_label);
      armor_msg.size = static_cast<int8_t>(armor.armor_size);
      armor_msg.pose.position.x = armor.t_vec.at<double>(0);
      armor_msg.pose.position.y = armor.t_vec.at<double>(1);
      armor_msg.pose.position.z = armor.t_vec.at<double>(2);
      armor_msg.pose.orientation = tf2::toMsg(tf2_quaternion);
      armors_msg.header.stamp = image_msg->header.stamp;
    }
    armors_msg.armors.emplace_back(armor_msg);
  }
  pub_armors_->publish(armors_msg);
}

void RecognitionNode::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr &camera_info_msg)
{
  // // Get camera intrinsic parameters
  camera_info.camera_matrix = cv::Mat(camera_info_msg->k);
  camera_info.dist_coeffs = camera_info_msg->d;
  camera_info.image_height = camera_info_msg->height;
  camera_info.image_width = camera_info_msg->width;
}
}  // namespace rm

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rm::RecognitionNode>());
  rclcpp::shutdown();

  return 0;
}
