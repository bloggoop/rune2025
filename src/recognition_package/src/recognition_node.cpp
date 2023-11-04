/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 20:39:41
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-01 16:34:54
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/src/recognition_node.cpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */
#include "recognition_package/recognition_node.hpp"

namespace rm
{
RecognitionNode::RecognitionNode(const rclcpp::NodeOptions & options)
: Node("recognition_node", options),
  num_classifier_(std::make_shared<NumClassifier>()),
  solve_(std::make_shared<SolvePose>())
{
  RCLCPP_INFO(this->get_logger(), "Recognition node start...");

  RCLCPP_INFO(this->get_logger(), "Declare Params...");
  declareParams();

  RCLCPP_INFO(this->get_logger(), "Check Params...");
  checkParams();

  RCLCPP_INFO(this->get_logger(), "Create subscription and publisher...");

  // Subscription image messages.
  sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
    kSubImageTopicName_, rclcpp::SensorDataQoS(),
    std::bind(&RecognitionNode::imageCallback, this, std::placeholders::_1));
  // Subscription camera_info_ messages.
  sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    kSubCameraInfoTopicName_, rclcpp::SensorDataQoS(),
    std::bind(&RecognitionNode::cameraInfoCallback, this, std::placeholders::_1));
  // Publish armors messages.
  pub_armors_ =
    this->create_publisher<autoaim_sys_interfaces::msg::Armors>(kPubArmorsTopicName_, 10);

  if (debug_)
  {
    RCLCPP_INFO(this->get_logger(), "Debug Mode.");
    using std::chrono_literals::operator""ms;
    time_ = this->create_wall_timer(100ms, std::bind(&RecognitionNode::paramsUpdater, this));
  }

  RCLCPP_INFO(this->get_logger(), "Constructor over.");
}
RecognitionNode::~RecognitionNode() = default;

RecognitionNode::Status RecognitionNode::detect(
  const std::shared_ptr<cv::Mat> & src_img, const std::shared_ptr<std::vector<Armor>> & armors)
{
  // 图像预处理
  if (UNLIKELY(Status::ERROR == preProcess(src_img, binary_img_)))
  {
    RCLCPP_ERROR(this->get_logger(), "preProcess error!");
    return Status::ERROR;
  }

  const std::shared_ptr<std::vector<LightBar>> lightbars = std::make_shared<std::vector<LightBar>>();
  if (UNLIKELY(Status::ERROR == findLightbar(binary_img_, lightbars)))
  {
    RCLCPP_ERROR(this->get_logger(), "findLightbar error!");
    return Status::ERROR;
  }
  if (UNLIKELY(lightbars->empty()))
  {
    RCLCPP_WARN(this->get_logger(), "The lightbars is empty");
    return Status::ERROR;
  }

  const std::shared_ptr<std::vector<LightBarCouple>> lightbar_couples =
    std::make_shared<std::vector<LightBarCouple>>();
  if (UNLIKELY(Status::ERROR == matchLightbarCouple(lightbars, lightbar_couples)))
  {
    RCLCPP_ERROR(this->get_logger(), "matchLightbarCouple error!");
    return Status::ERROR;
  }
  if (UNLIKELY(true == lightbar_couples->empty()))
  {
    RCLCPP_WARN(this->get_logger(), "Input lightbar_couples is empty");
    return Status::ERROR;
  }

  if (UNLIKELY(Status::ERROR == getArmor(lightbar_couples, armors)))
  {
    RCLCPP_ERROR(this->get_logger(), "getArmor error!");
    return Status::ERROR;
  }
  return Status::OK;
}

void RecognitionNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & image_msg)
{
  // 将 ROS2 sensor_msgs::msg::Image message 转换为 cv::Mat
  const std::shared_ptr<cv::Mat> image_src =
    std::make_shared<cv::Mat>(cv_bridge::toCvShare(image_msg, "rgb8")->image);
//  auto cost = this->now() - image_msg->header.stamp;
//  RCLCPP_INFO(this->get_logger(), "Time cost: %f", cost.seconds());
  if (UNLIKELY(debug_))
  {
    *debug_img_ = image_src->clone();
  }
//  if (UNLIKELY(debug_))
//  {
//    cv::imshow("debug_fuck", *debug_img_);
//    cv::waitKey(1);
//  }

  if (UNLIKELY(image_src->empty()))
  {
    RCLCPP_ERROR(this->get_logger(), "image is empty!");
    return;
  }

  std::shared_ptr<std::vector<Armor>> armors = std::make_shared<std::vector<Armor>>();
  // 从图像中识别装甲板
  if (UNLIKELY(Status::ERROR == detect(image_src, armors)))
  {
    RCLCPP_INFO(this->get_logger(), "detect error!");
    return;
  }

  if (UNLIKELY(armors->empty()))
  {
    RCLCPP_WARN(this->get_logger(), "No armor!");
    return;
  }

  if (UNLIKELY(debug_))
  {
    cv::imshow("debug", *debug_img_);
    cv::waitKey(1);
  }

  // Publish armors
  autoaim_sys_interfaces::msg::Armors armors_msg;
  armors_msg.header.stamp = image_msg->header.stamp;
  armors_msg.header.frame_id = "camera_frame";

  // Build message
  for (const auto & armor : *armors)
  {
    cv::Mat rot_mat;
    cv::Rodrigues(armor.r_vec, rot_mat);

    const tf2::Matrix3x3 tf2_rot_mat(
      rot_mat.at<double>(0, 0), rot_mat.at<double>(0, 1), rot_mat.at<double>(0, 2),
      rot_mat.at<double>(1, 0), rot_mat.at<double>(1, 1), rot_mat.at<double>(1, 2),
      rot_mat.at<double>(2, 0), rot_mat.at<double>(2, 1), rot_mat.at<double>(2, 2));
    tf2::Quaternion tf2_quaternion;
    tf2_rot_mat.getRotation(tf2_quaternion);

    autoaim_sys_interfaces::msg::Armor armor_msg;
    armor_msg.label = armor.armor_label;
    armor_msg.size = static_cast<int8_t>(armor.armor_size);
    armor_msg.pose.position.x = armor.t_vec.at<double>(2);
    armor_msg.pose.position.y = -armor.t_vec.at<double>(0);
    armor_msg.pose.position.z = armor.t_vec.at<double>(1);

    armor_msg.pose.orientation = tf2::toMsg(tf2_quaternion);
    armors_msg.armors.emplace_back(armor_msg);
  }
  pub_armors_->publish(armors_msg);
}

void RecognitionNode::cameraInfoCallback(
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg)
{
  // 从相机节点更新相机参数
//  camera_info_.camera_matrix.at<double>(0, 0) = camera_info_msg->k[0];
//  camera_info_.camera_matrix.at<double>(0, 1) = camera_info_msg->k[1];
//  camera_info_.camera_matrix.at<double>(0, 2) = camera_info_msg->k[2];
//  camera_info_.camera_matrix.at<double>(1, 0) = camera_info_msg->k[3];
//  camera_info_.camera_matrix.at<double>(1, 1) = camera_info_msg->k[4];
//  camera_info_.camera_matrix.at<double>(1, 2) = camera_info_msg->k[5];
//  camera_info_.camera_matrix.at<double>(2, 0) = camera_info_msg->k[6];
//  camera_info_.camera_matrix.at<double>(2, 1) = camera_info_msg->k[7];
//  camera_info_.camera_matrix.at<double>(2, 2) = camera_info_msg->k[8];
  camera_info_.camera_matrix = camera_info_msg->k;
  camera_info_.dist_coeffs = camera_info_msg->d;
  solve_->update(camera_info_.camera_matrix, camera_info_.dist_coeffs);
  camera_info_.image_height = camera_info_msg->height;
  camera_info_.image_width = camera_info_msg->width;
}
}  // namespace rm

//int main(int argc, char ** argv)
//{
//  rclcpp::init(argc, argv);
//  rclcpp::spin(std::make_shared<rm::RecognitionNode>());
//  rclcpp::shutdown();
//
//  return 0;
//}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::RecognitionNode)
