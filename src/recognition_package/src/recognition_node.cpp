/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 20:39:41
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-01 02:03:16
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

    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>("image", rclcpp::SensorDataQoS(),
                                                                    std::bind(&RecognitionNode::imageCallback, this, std::placeholders::_1)); // Create a subscriber to receive image messages.
    sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>("camera_info", rclcpp::SensorDataQoS(),
                                                                               std::bind(&RecognitionNode::cameraInfoCallback, this, std::placeholders::_1)); // Create a subscriber to receive camera_info messages.
  }
  RecognitionNode::~RecognitionNode()
  {
  }

  Status RecognitionNode::detect(const cv::Mat &src_img, std::vector<Armor> &armors)
  {
    if (rm::Status::OK != pretreat(src_img, binary_img))
    {
      return rm::Status::ERROR;
    }
    std::vector<LightBar> lightbars = {};
    if (rm::Status::OK != findLightbar(binary_img, lightbars))
    {
      return rm::Status::ERROR;
    }
    std::vector<LightBarCouple> lightbar_couples = {};
    if (rm::Status::OK != matchLightbarCouple(lightbars, lightbar_couples))
    {
      return rm::Status::ERROR;
    }
    if (rm::Status::OK != getArmor(lightbar_couples, armors))
    {
      return rm::Status::ERROR;
    }
    return rm::Status::OK;
  }

  void RecognitionNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg)
  {
    // Convert ROS img to cv::Mat
    cv::Mat image_src = cv_bridge::toCvShare(image_msg, "rgb8")->image;

    // debug
    cv::imshow("image", image_src);
    cv::waitKey(1);

    if (true == image_src.empty())
    {
      RCLCPP_ERROR(this->get_logger(), "image is empty!");
      return;
    }
    std::vector<rm::Armor> armors = {};
    if (rm::Status::OK != detect(image_src, armors))
    {
      RCLCPP_INFO(this->get_logger(), "detect error!");
    }
  }

  void RecognitionNode::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr &camera_info_msg)
  {
    // // Get camera intrinsic parameters
    camera_info.camera_matrix = cv::Mat(camera_info_msg->k);
    camera_info.dist_coeffs = camera_info_msg->d;
    camera_info.image_height = camera_info_msg->height;
    camera_info.image_width = camera_info_msg->width;
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rm::RecognitionNode>());
  rclcpp::shutdown();

  return 0;
}
