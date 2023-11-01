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
RecognitionNode::RecognitionNode()
: Node("recognition_node"),
  num_classifier_(std::make_shared<NumClassifier>()),
  solve_(std::make_shared<SolvePose>())
{
  RCLCPP_INFO(this->get_logger(), "Recognition node start...");

  RCLCPP_INFO(this->get_logger(), "Declare Params...");
  try
  {
    debug_ = this->declare_parameter<bool>("debug", false);

    params_.binarization_threshold_min =
      this->declare_parameter<double>("binarization_threshold_min", 0.0);
    params_.contour_h_w_ratio_min = this->declare_parameter<double>("contour_h_w_ratio_min", 0.0);
    params_.contour_h_w_ratio_max = this->declare_parameter<double>("contour_h_w_ratio_max", 0.0);
    params_.contour_area_min = this->declare_parameter<double>("contour_area_min", 0.0);
    params_.contour_area_max = this->declare_parameter<double>("contour_area_max", 0.0);
    params_.contour_fit_degree_min = this->declare_parameter<double>("contour_fit_degree_min", 0.0);
    params_.lightbar_length_min = this->declare_parameter<double>("lightbar_length_min", 0.0);
    params_.angle_diff_max = this->declare_parameter<double>("angle_diff_max", 0.0);
    params_.length_ratio_max = this->declare_parameter<double>("length_ratio_max", 0.0);
    params_.mean_length_dist_ratio_min =
      this->declare_parameter<double>("mean_length_dist_ratio_min", 0.0);
    params_.mean_length_dist_ratio_max =
      this->declare_parameter<double>("mean_length_dist_ratio_max", 0.0);
    params_.blue_length_scale = this->declare_parameter<double>("blue_length_scale", 0.0);
    params_.red_length_scale = this->declare_parameter<double>("red_length_scale", 0.0);
    params_.dnn_threshold = this->declare_parameter<double>("dnn_threshold", 0.0);
    params_.armor_perpendicularity_min =
      this->declare_parameter<double>("armor_perpendicularity_min", 0.0);

    params_.lightbar_length = this->declare_parameter<double>("lightbar_length", 55.0);
    params_.small_armor_width = this->declare_parameter<double>("small_armor_width", 135.0);
    params_.big_armor_width = this->declare_parameter<double>("big_armor_width", 229.0);

    paramsUpdater();
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }

  RCLCPP_INFO(this->get_logger(), "Check Params...");
  try
  {
    std::vector<rclcpp::Parameter> show_params = this->get_parameters(
      {"debug", "binarization_threshold_min", "contour_h_w_ratio_min", "contour_h_w_ratio_max",
       "contour_area_min", "contour_area_max", "contour_fit_degree_min", "lightbar_length_min",
       "angle_diff_max", "length_ratio_max", "mean_length_dist_ratio_min",
       "mean_length_dist_ratio_max", "blue_length_scale", "red_length_scale", "dnn_threshold",
       "armor_perpendicularity_min", "lightbar_length", "small_armor_width", "big_armor_width"});
    for (const auto & param : show_params)
    {
      if ("double" == param.get_type_name())
      {
        RCLCPP_INFO(this->get_logger(), "%s = %f", param.get_name().c_str(), param.as_double());
      }
      else if ("bool" == param.get_type_name())
      {
        RCLCPP_INFO(this->get_logger(), "%s = %d", param.get_name().c_str(), param.as_bool());
      }
    }
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Load Params error: %s", e.what());
  }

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

  if (true == debug_)
  {
    RCLCPP_INFO(this->get_logger(), "Debug Mode.");
    using std::chrono_literals::operator""ms;
    time_ = this->create_wall_timer(100ms, std::bind(&RecognitionNode::paramsUpdater, this));
  }

  RCLCPP_INFO(this->get_logger(), "Constructor over.");
}
RecognitionNode::~RecognitionNode() {}

RecognitionNode::Status RecognitionNode::detect(
  const std::shared_ptr<cv::Mat> & src_img, const std::shared_ptr<std::vector<Armor>> & armors)
{
  // 图像预处理
  if (UNLIKELY(Status::OK != pretreat(src_img, binary_img_)))
  {
    RCLCPP_ERROR(this->get_logger(), "pretreat error!");
    return Status::ERROR;
  }

  std::shared_ptr<std::vector<LightBar>> lightbars = std::make_shared<std::vector<LightBar>>();
  if (UNLIKELY(Status::OK != findLightbar(binary_img_, lightbars)))
  {
    RCLCPP_ERROR(this->get_logger(), "findLightbar error!");
    return Status::ERROR;
  }

  std::shared_ptr<std::vector<LightBarCouple>> lightbar_couples =
    std::make_shared<std::vector<LightBarCouple>>();
  if (UNLIKELY(Status::OK != matchLightbarCouple(lightbars, lightbar_couples)))
  {
    RCLCPP_ERROR(this->get_logger(), "matchLightbarCouple error!");
    return Status::ERROR;
  }
  if (UNLIKELY(Status::OK != getArmor(lightbar_couples, armors)))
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

  if (UNLIKELY(true == debug_))
  {
    *debug_img_ = image_src->clone();
  }

  if (UNLIKELY(true == image_src->empty()))
  {
    RCLCPP_ERROR(this->get_logger(), "image is empty!");
    return;
  }

  std::shared_ptr<std::vector<Armor>> armors = std::make_shared<std::vector<Armor>>();
  // 从图像中识别装甲板
  if (UNLIKELY(Status::OK != detect(image_src, armors)))
  {
    RCLCPP_INFO(this->get_logger(), "detect error!");
    return;
  }

  if (UNLIKELY(true == armors->empty()))
  {
    RCLCPP_WARN(this->get_logger(), "No armor!");
    return;
  }

  if (UNLIKELY(true == debug_))
  {
    cv::imshow("debug", *debug_img_);
    cv::waitKey(1);
  }

  // Publish armors
  autoaim_sys_interfaces::msg::Armors armors_msg;
  armors_msg.header.stamp = image_msg->header.stamp;
  armors_msg.header.frame_id = "camera_frame";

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
    armor_msg.number = static_cast<int8_t>(armor.armor_label);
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
  camera_info_.camera_matrix.at<double>(0, 0) = camera_info_msg->k[0];
  camera_info_.camera_matrix.at<double>(0, 1) = camera_info_msg->k[1];
  camera_info_.camera_matrix.at<double>(0, 2) = camera_info_msg->k[2];
  camera_info_.camera_matrix.at<double>(1, 0) = camera_info_msg->k[3];
  camera_info_.camera_matrix.at<double>(1, 1) = camera_info_msg->k[4];
  camera_info_.camera_matrix.at<double>(1, 2) = camera_info_msg->k[5];
  camera_info_.camera_matrix.at<double>(2, 0) = camera_info_msg->k[6];
  camera_info_.camera_matrix.at<double>(2, 1) = camera_info_msg->k[7];
  camera_info_.camera_matrix.at<double>(2, 2) = camera_info_msg->k[8];
  camera_info_.dist_coeffs = camera_info_msg->d;
  solve_->update(camera_info_.camera_matrix, camera_info_.dist_coeffs);
  camera_info_.image_height = camera_info_msg->height;
  camera_info_.image_width = camera_info_msg->width;
}
}  // namespace rm

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rm::RecognitionNode>());
  rclcpp::shutdown();

  return 0;
}
