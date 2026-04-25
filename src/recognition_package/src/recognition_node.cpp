/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 20:39:41
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-11-30 23:00:00
 * @FilePath: src/recognition_package/src/recognition_node.cpp
 * @Description: Recognition Node.
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */
#include "recognition_package/recognition_node.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace rm
{
RecognitionNode::RecognitionNode(const rclcpp::NodeOptions & options)
: Node("recognition_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Recognition node start...");
  RCLCPP_DEBUG(this->get_logger(), "Declare Params...");
  declareParams();
  RCLCPP_DEBUG(this->get_logger(), "Declare Params over.");
  RCLCPP_DEBUG(this->get_logger(), "Check Params...");
  checkParams();
  RCLCPP_DEBUG(this->get_logger(), "Check Params over.");
  RCLCPP_DEBUG(this->get_logger(), "Load Params...");
  loadParams();
  RCLCPP_DEBUG(this->get_logger(), "Load Params over.");
  RCLCPP_DEBUG(this->get_logger(), "Build Number Classifier...");
  // Build Number Classifier
  num_classifier_ = std::make_unique<NumClassifier>(
    model_path_.model_01, model_path_.model_cla8, model_path_.model_all);
  num_classifier_->classifier_threshold() = params_.classifier_threshold;

  RCLCPP_DEBUG(this->get_logger(), "Build Number Classifier over.");
  // Subscription image messages.
  RCLCPP_DEBUG(this->get_logger(), "Create subscription and publisher...");
  
  const bool is_use_buffer = this->get_parameter("is_use_buffer").as_bool();
  std::function<void(const sensor_msgs::msg::Image::SharedPtr)>  image_callback;
  if (is_use_buffer)
  {
    image_callback = [this](const sensor_msgs::msg::Image::SharedPtr msg)
    {
      image_buffer_.try_enqueue(std::move(msg));
    };
    image_thread_ = std::jthread([this] {
      while (rclcpp::ok())
      {
        sensor_msgs::msg::Image::SharedPtr image_msg;
        this->image_buffer_.wait_dequeue(image_msg);

        if (this->image_buffer_.max_capacity()-1 <= this->image_buffer_.size_approx())
        {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000, "Image buffer is full.");
        }
        
        imageCallback(image_msg);
      }
    });
  }
  else
  {
    image_callback = [this](const sensor_msgs::msg::Image::SharedPtr msg)
    {
      imageCallback(std::move(msg));
    };
  }

  sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
    sub_image_topic_name_,
    rclcpp::SensorDataQoS(),
    image_callback
    );

  // Subscription camera_info_ messages.
  sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    sub_camera_info_topic_name_,
    rclcpp::SensorDataQoS(),
    std::bind(&RecognitionNode::cameraInfoCallback, this, std::placeholders::_1));

  // Publish armors messages.
  pub_units_ = this->create_publisher<autoaim_sys_interfaces::msg::Units>(
      std::string{this->get_name()} + pub_armors_topic_name_,
      10);
  RCLCPP_DEBUG(this->get_logger(), "Create subscription and publisher over.");

  using std::chrono_literals::operator""ms;
  status_time_ = this->create_wall_timer(
    200ms,
    std::bind(&RecognitionNode::statusUpdate, this));
  const int node_status = this->declare_parameter<int>("NodeStatus", 1);
  node_status_ = (node_status == 1) ? NodeStatus::ON_ACTIVATE : NodeStatus::ON_DEACTIVATE;

  time_ = this->create_wall_timer(
    100ms,
    std::bind(&RecognitionNode::paramsUpdater, this));

  if (debug_)
  {
    RCLCPP_WARN(this->get_logger(), "Debug Mode.");
    RCLCPP_INFO(this->get_logger(), "Create Debug mode subscription and publisher...");
    pub_debug_expense_ = this->create_publisher<autoaim_sys_interfaces::msg::DebugExpense>(
      std::string{this->get_name()} + pub_debug_expense_topic_name_,
      10);
    debug_src_image_pub_        = image_transport::create_publisher(this, std::string{this->get_name()} + pub_debug_src_topic_name_);
    debug_rec_image_pub_        = image_transport::create_publisher(this, std::string{this->get_name()} + pub_debug_rec_topic_name_);

    debug_classifier_input_pub_ = image_transport::create_publisher(this, std::string{this->get_name()} + pub_debug_classifier_input_topic_name_);
    RCLCPP_INFO(this->get_logger(), "Create Debug mode subscription and publisher over.");
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "Release Mode.");
    RCLCPP_INFO(this->get_logger(), "Clean Debug mode subscription and publisher...");
    pub_debug_expense_.reset();
    debug_src_image_pub_.shutdown();
    debug_rec_image_pub_.shutdown();
    debug_classifier_input_pub_.shutdown();
    RCLCPP_INFO(this->get_logger(), "Clean Debug mode subscription and publisher over.");
  }
  RCLCPP_DEBUG(this->get_logger(), "Constructor over.");
  RCLCPP_INFO(this->get_logger(), "Recognition node start.");
}

void RecognitionNode::statusUpdate()
{
  const int node_status = this->get_parameter("NodeStatus").as_int();
  const NodeStatus next_node_status = (node_status == 1) ? NodeStatus::ON_ACTIVATE : NodeStatus::ON_DEACTIVATE;
  if (node_status_ != next_node_status)
  {
    if (next_node_status == NodeStatus::ON_ACTIVATE)
    {
      sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
        sub_image_topic_name_,
        rclcpp::SensorDataQoS(),
        std::bind(&RecognitionNode::imageCallback, this, std::placeholders::_1));

    // Subscription camera_info_ messages.
      sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        sub_camera_info_topic_name_,
        rclcpp::SensorDataQoS(),
        std::bind(&RecognitionNode::cameraInfoCallback, this, std::placeholders::_1));
      RCLCPP_WARN(this->get_logger(), "Recognition node status is activated.");
    }
    else
    {
      sub_image_->clear_on_new_intra_process_message_callback();
      sub_image_.reset();
      sub_camera_info_->clear_on_new_intra_process_message_callback();
      sub_camera_info_.reset();
      RCLCPP_WARN(this->get_logger(), "Recognition node status is deactivated.");
    }
    node_status_ = next_node_status;
  }
}

void RecognitionNode::detect(
  const cv::Mat                             & src_img,
  const std::unique_ptr<std::vector<Armor>> & armors)
{
  // clear
  armors_->clear();
  lightbars_->clear();
  lightbar_couples_->clear();

  if (UNLIKELY(true == src_img.empty()))
  {
    throw std::runtime_error("The src_img is empty");
  }

  debug_expense_.split = compute_expense([&](){
    cv::split(src_img, *channel_imgs_);
  });

  debug_expense_.cvtColor = compute_expense([&](){
    cv::cvtColor(src_img, *gray_img_, cv::COLOR_BGR2GRAY);
  });

  debug_expense_.threshold = compute_expense([&](){
    cv::threshold(
      *gray_img_, *binary_img_,
      params_.binarization_threshold_min, 255, cv::THRESH_BINARY);
  });

  debug_expense_.findLightbar = compute_expense([&](){
    findLightbar(*binary_img_, lightbars_);
  });

  if (lightbars_->empty()) return;

  debug_expense_.matchLightbarCouple = compute_expense([&](){
    matchLightbarCouple(*lightbars_, lightbar_couples_);
  });

  if (lightbar_couples_->empty()) return;

  debug_expense_.getArmor = compute_expense([&](){
    getArmor(*lightbar_couples_, armors);
  });
}

void RecognitionNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& image_msg)
{
  const auto total_start_stamp = this->now();
  debug_expense_.debug = std::chrono::microseconds::zero();

  // 将 ROS2 sensor_msgs::msg::Image message 转换为 cv::Mat
  *src_image_ = cv_bridge::toCvShare(image_msg, "bgr8")->image;
  // auto t1 = this->now();
  // cv::cvtColor(cv_bridge::toCvCopy(image_msg, image_msg->encoding)->image, *src_image_, cv::COLOR_BayerBG2BGR); 
  // auto t2 = this->now();

  // // RCLCPP_INFO(get_logger(), "%lf ms", (t2-t1).seconds() * 1e3);
  // Publish Recognition image
  if (UNLIKELY(debug_params_.rec && debug_))
  {
    debug_expense_.debug += compute_expense([&](){
      debug_rec_image_pub_.publish(cv_bridge::CvImage(image_msg->header, "bgr8", *debug_img_).toImageMsg());
    });
  }
  // Debug
  if (UNLIKELY(debug_params_.src && debug_))
  {
    debug_expense_.debug += compute_expense([&](){
      debug_src_image_pub_.publish(cv_bridge::CvImage(image_msg->header, "bgr8", *src_image_).toImageMsg());
    });
  }
  // if (UNLIKELY(debug_params_.thr && debug_))
  // {
  //   debug_expense_.debug += compute_expense([&](){
  //     debug_thr_image_pub_.publish(cv_bridge::CvImage(image_msg->header, "mono8", *binary_img_).toImageMsg());
  //   });
  // }
  if (UNLIKELY(debug_params_.rec && debug_))
  {
    debug_expense_.debug += compute_expense([&](){
      *debug_img_ = src_image_->clone();
    });
  }
  if (UNLIKELY(debug_params_.thr && debug_))
  {
    debug_expense_.debug += compute_expense([&](){
      debug_thr_image_pub_.publish(cv_bridge::CvImage(image_msg->header, "mono8", *binary_img_).toImageMsg());
    });
  }

  if (UNLIKELY(src_image_->empty()))
  {
    RCLCPP_ERROR(this->get_logger(), "image is empty!");
    return;
  }

  try
  {
    detect(*src_image_, armors_);
  }
  catch (const std::exception & e)
  {
    RCLCPP_WARN(this->get_logger(), "detect error: %s", e.what());
    lightbars_->clear();
    lightbar_couples_->clear();
    armors_->clear();
    return;
  }

  if (UNLIKELY(armors_->empty())) return;

  // Publish units
  autoaim_sys_interfaces::msg::Units units;
  units.header.stamp    = image_msg->header.stamp;
  units.header.frame_id = image_msg->header.frame_id;

  // Build message
  for (const auto & armor : *armors_)
  {
    const cv::Mat OpenCV_2_REP103 = (cv::Mat_<double>(3,3)
      << 0,0,1,
        -1,0,0,
         0,-1,0);
    const cv::Mat t_vec_REP103 = OpenCV_2_REP103 * armor.t_vec;
    const cv::Mat r_vec_REP103 = OpenCV_2_REP103 * armor.r_vec;
    std::vector<cv::Mat> t_vec_REP103s;
    std::vector<cv::Mat> r_vec_REP103s;
    for (const auto& t_vec : armor.t_vecs)
    {
      t_vec_REP103s.emplace_back(OpenCV_2_REP103 * t_vec);
    }
    for (const auto& r_vec : armor.r_vecs)
    {
      r_vec_REP103s.emplace_back(OpenCV_2_REP103 * r_vec);
    }

    auto& match_unit = units.units.at(label_2_index.at(armor.armor_label));
    const auto unit_type = getUnitType(armor.armor_label, armor.armor_size);
    if (unit_type == "Impossible")
    {
      RCLCPP_WARN(this->get_logger(), "Impossible to match the unit type of %s, %s",
      armor.armor_label.c_str(), armor.armor_size == ArmorSize::BIG ? "BIG" : "SMALL");
      continue;
    }

    match_unit.unit_type = unit_type;

    autoaim_sys_interfaces::msg::Armor armor_msg;
    armor_msg.armor_angle_points.resize(8);
    for (size_t i = 0; i < 4; ++i) 
    {
      armor_msg.armor_angle_points[i * 2]     = static_cast<float>(armor.lightbar_angle_points[i].x);
      armor_msg.armor_angle_points[i * 2 + 1] = static_cast<float>(armor.lightbar_angle_points[i].y);
    }


    armor_msg.image_points.resize(4);
    for (size_t i = 0; i < 4; ++i)
    {
      // TODO: use rep103 for all, but now use OpenCV for compatibility
      armor_msg.image_points.at(i).x = armor.lightbar_angle_points[i].x;
      armor_msg.image_points.at(i).y = armor.lightbar_angle_points[i].y;
      armor_msg.image_points.at(i).z = 0.0;
    }

    std::array<cv::Point2f, 4> undistort_lightbar_angle_points{};
    cv::undistortPoints(
      armor.lightbar_angle_points,
      undistort_lightbar_angle_points,
      camera_info_.camera_matrix,
      camera_info_.dist_coeffs);

    armor_msg.norm_image_points.resize(4);
    for (size_t i = 0; i < 4; ++i)
    {
      // Convert OpenCV to REP103 standard norm image points
      armor_msg.norm_image_points[i].x = 1.0;
      armor_msg.norm_image_points[i].y = -undistort_lightbar_angle_points[i].x;
      armor_msg.norm_image_points[i].z = -undistort_lightbar_angle_points[i].y;
    }

    armor_msg.std_object_points.resize(4);
    for (size_t i = 0; i < 4; ++i) 
    {
      // Convert OpenCV to REP103 standard object points
      armor_msg.std_object_points[i].x =  armor.object_points[i].z / 1e3;
      armor_msg.std_object_points[i].y = -armor.object_points[i].x / 1e3;
      armor_msg.std_object_points[i].z = -armor.object_points[i].y / 1e3;
    }

    armor_msg.object_points.resize(4);
    for (size_t i = 0; i < 4; ++i) 
    {
      armor_msg.object_points[i].x = static_cast<float>(armor.object_points[i].x);
      armor_msg.object_points[i].y = static_cast<float>(armor.object_points[i].y);
      armor_msg.object_points[i].z = static_cast<float>(armor.object_points[i].z);
    }
    armor_msg.l_angle          = armor.l_angle;
    armor_msg.r_angle          = armor.r_angle;

    armor_msg.left_light_bar.center_x = armor.left_lightbar.center.x;
    armor_msg.left_light_bar.center_y = armor.left_lightbar.center.y;
    armor_msg.left_light_bar.angle = deg2rad(armor.left_lightbar.angle);
    armor_msg.left_light_bar.height = armor.left_lightbar.size.height;
    armor_msg.left_light_bar.width = armor.left_lightbar.size.width;

    armor_msg.right_light_bar.center_x = armor.right_lightbar.center.x;
    armor_msg.right_light_bar.center_y = armor.right_lightbar.center.y;
    armor_msg.right_light_bar.angle = deg2rad(armor.right_lightbar.angle);
    armor_msg.right_light_bar.height = armor.right_lightbar.size.height;
    armor_msg.right_light_bar.width = armor.right_lightbar.size.width;

    armor_msg.label            = armor.armor_label;
    armor_msg.size             = ArmorSize::SMALL == armor.armor_size ? "Small" : "Big";
    armor_msg.pose.position.x  = t_vec_REP103.at<double>(0) / 1.0e3;
    armor_msg.pose.position.y  = t_vec_REP103.at<double>(1) / 1.0e3;
    armor_msg.pose.position.z  = t_vec_REP103.at<double>(2) / 1.0e3;
    for (size_t i = 0; i < t_vec_REP103s.size(); ++i)
    {
      geometry_msgs::msg::Pose ippe_pose;
      ippe_pose.position.x = t_vec_REP103s.at(i).at<double>(0) / 1.0e3;
      ippe_pose.position.y = t_vec_REP103s.at(i).at<double>(1) / 1.0e3;
      ippe_pose.position.z = t_vec_REP103s.at(i).at<double>(2) / 1.0e3;
      cv::Mat r_mat;
      cv::Rodrigues(r_vec_REP103s.at(i), r_mat);
      tf2::Matrix3x3 tf2_rot_mat(
        r_mat.at<double>(0, 0), r_mat.at<double>(0, 1), r_mat.at<double>(0, 2),
        r_mat.at<double>(1, 0), r_mat.at<double>(1, 1), r_mat.at<double>(1, 2),
        r_mat.at<double>(2, 0), r_mat.at<double>(2, 1), r_mat.at<double>(2, 2));

      tf2::Quaternion tf2_quaternion;
      tf2_rot_mat.getRotation(tf2_quaternion);
      ippe_pose.orientation = tf2::toMsg(tf2_quaternion);
      armor_msg.ippe_poses.emplace_back(ippe_pose);
    }
  
    cv::Mat r_mat;
    cv::Rodrigues(r_vec_REP103, r_mat);
    tf2::Matrix3x3 tf2_rot_mat(
      r_mat.at<double>(0, 0), r_mat.at<double>(0, 1), r_mat.at<double>(0, 2),
      r_mat.at<double>(1, 0), r_mat.at<double>(1, 1), r_mat.at<double>(1, 2),
      r_mat.at<double>(2, 0), r_mat.at<double>(2, 1), r_mat.at<double>(2, 2));

    tf2::Quaternion tf2_quaternion;
    tf2_rot_mat.getRotation(tf2_quaternion);
    armor_msg.pose.orientation = tf2::toMsg(tf2_quaternion);
    armor_msg.ippe_reproj_errors = armor.reproj_errors;
    match_unit.armors.emplace_back(armor_msg);
  }
  if (!units.units.empty()) pub_units_->publish(units);

  const auto total_end_stamp = this->now();
  debug_expense_.total = (total_end_stamp - total_start_stamp).to_chrono<std::chrono::microseconds>();
  debug_expense_.net_total = debug_expense_.total - debug_expense_.debug;

  // Publish Recognition image
  if (UNLIKELY(debug_params_.rec && debug_))
  {
    debug_expense_.debug += compute_expense([&](){
      debug_rec_image_pub_.publish(cv_bridge::CvImage(image_msg->header, "bgr8", *debug_img_).toImageMsg());
    });
  }
  // Publish Debug Expense
  // Build message
  if (UNLIKELY(debug_))
  {
    autoaim_sys_interfaces::msg::DebugExpense debug_expense_msg;
    debug_expense_msg.header.frame_id       = "DebugExpense";
    debug_expense_msg.header.stamp          = this->now();
    debug_expense_msg.split                 = static_cast<double>(debug_expense_.split.count())               / 1000.0;
    debug_expense_msg.cvt_color             = static_cast<double>(debug_expense_.cvtColor.count())            / 1000.0;
    debug_expense_msg.threshold             = static_cast<double>(debug_expense_.threshold.count())           / 1000.0;
    debug_expense_msg.find_lightbar         = static_cast<double>(debug_expense_.findLightbar.count())        / 1000.0;
    debug_expense_msg.find_contours         = static_cast<double>(debug_expense_.findContours.count())        / 1000.0;
    debug_expense_msg.match_lightbar_couple = static_cast<double>(debug_expense_.matchLightbarCouple.count()) / 1000.0;
    debug_expense_msg.get_armor             = static_cast<double>(debug_expense_.getArmor.count())            / 1000.0;
    debug_expense_msg.classifier            = static_cast<double>(debug_expense_.classifier.count())          / 1000.0;
    debug_expense_msg.total                 = static_cast<double>(debug_expense_.total.count())               / 1000.0;
    debug_expense_msg.net_total             = static_cast<double>(debug_expense_.net_total.count())           / 1000.0;
    pub_debug_expense_->publish(debug_expense_msg);
  }
}

std::string RecognitionNode::getUnitType(const std::string& armor_label, const ArmorSize& armor_size) const
{
  /*
    Unit Type Judgement

    | Armor Size | Armor Label | Unit Type      |
    |------------|-------------|----------------|
    | BIG        | One         | Hero           |
    | BIG        | Two         | Impossible     |
    | BIG        | Three       | Impossible     |
    | BIG        | Four        | Impossible     |
    | BIG        | Five        | Impossible     |
    | BIG        | Outpost     | Impossible     |
    | BIG        | Sentry      | Impossible     |
    | BIG        | Base        | Impossible     |
    | SMALL      | One         | Impossible     |
    | SMALL      | Two         | Engineer       |
    | SMALL      | Three       | ODWInfantry    |
    | SMALL      | Four        | ODWInfantry    |
    | SMALL      | Five        | ODWInfantry    |
    | SMALL      | Outpost     | Outpost        |
    | SMALL      | Sentry      | Sentry         |
    | SMALL      | Base        | Base           |

  */

  if (ArmorSize::BIG == armor_size)
  {
    if (armor_label == "One") return "Hero";
    if (armor_label == "Three" || armor_label == "Four" || armor_label == "Five") return "Impossible";
  }
  else
  {
    if (armor_label == "Two") return "Engineer";
    if (armor_label == "Outpost") return "Outpost";
    if (armor_label == "Sentry") return "Sentry";
    if (armor_label == "Three" || armor_label == "Four" || armor_label == "Five") return "ODWInfantry";
    if (armor_label == "Base") return "Base";
  }
  return "Impossible";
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
  camera_info_.dist_coeffs  = camera_info_msg->d;
  solve_->update(camera_info_.camera_matrix, camera_info_.dist_coeffs);
  camera_info_.image_height = camera_info_msg->height;
  camera_info_.image_width  = camera_info_msg->width;
}
}  // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::RecognitionNode)
