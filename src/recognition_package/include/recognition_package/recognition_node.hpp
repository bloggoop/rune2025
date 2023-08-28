/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 21:08:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-08-27 20:28:08
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/include/recognition_package/recognition_node.hpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#ifndef DECOGNITION_NODE_HPP_
#define DECOGNITION_NODE_HPP_

// ROS
#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <std_msgs/msg/string.hpp>
#include<sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "recognition_package/recognition.hpp"

namespace rm
{
    class RecognitionNode : public rclcpp::Node
    {
    public:
        RecognitionNode();
        ~RecognitionNode();

    private:
        // void init();
        // void init_publisher();
        // void init_subscriber();
        // void init_server();
        // void init_client();

        void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& image_msg);
        void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& camera_info_msg);

        rm::Recognition recognition_;

        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
    };
}

#endif // DECOGNITION_NODE_HPP_