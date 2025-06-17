/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-04-10 11:00:00
* @FilePath: src/transform/src/coordinate/coordinate.hpp
* @Description: Coordinate Transform Node.
*
* Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
*/

#include "transform/coordinate/coordinate.hpp"

namespace rm::transform
{
Coordinate::Coordinate(const rclcpp::NodeOptions& options)
: Node("coordinate", options)
{
  RCLCPP_INFO(get_logger(), "Coordinate Transform Node Started...");

  declareParams();
  loadParams();

  // Build ROS2 Components
  const std::string sub_camera_units_topic = get_parameter("sub_camera_units_topic_name").as_string();
  const std::string pub_odom_units_topic   = get_parameter("pub_odom_units_topic_name").as_string();
  const std::string pub_camera2odom_topic  = get_parameter("pub_camera2odom_topic_name").as_string();
  const std::string pub_time_match_debug_yaw_topic = get_parameter("pub_debug_time_match_yaw_topic_name").as_string();
  const std::string pub_time_match_debug_pitch_topic = get_parameter("pub_debug_time_match_pitch_topic_name").as_string();
  source_frame_                            = get_parameter("source_frame").as_string();
  target_frame_                            = get_parameter("target_frame").as_string();

  pub_odom_units_ =
    this->create_publisher<autoaim_sys_interfaces::msg::Units>(
      pub_odom_units_topic,
      10);

  pub_camera2odom_ =
    this->create_publisher<geometry_msgs::msg::TransformStamped>(
      pub_camera2odom_topic,
      10);

  // TF2
  // message_filter
  std::chrono::duration<int> buffer_timeout(10);
  tf2_buffer_ =
      std::make_shared<tf2_ros::Buffer>(this->get_clock());
  const auto timer_interface =
      std::make_shared<tf2_ros::CreateTimerROS>(
          this->get_node_base_interface(),
          this->get_node_timers_interface());
  tf2_buffer_->setCreateTimerInterface(timer_interface);
  tf2_listener_ =
    std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  // Subscribe
  units_sub_.subscribe(this, sub_camera_units_topic);
  tf2_filter_ =
      std::make_shared<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Units>>(
          // units_sub_,
          *tf2_buffer_,
          target_frame_,
          100,
          this->get_node_logging_interface(),
          this->get_node_clock_interface(),
          buffer_timeout);
  // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
  tf2_filter_->registerCallback(&Coordinate::unitsCallback, this);

  // Debug for Time Match
  pub_debug_time_match_yaw_ =
    this->create_publisher<std_msgs::msg::Float64>(
      pub_time_match_debug_yaw_topic,
      10);
  pub_debug_time_match_pitch_ =
    this->create_publisher<std_msgs::msg::Float64>(
      pub_time_match_debug_pitch_topic,
      10);
}

void Coordinate::unitsCallback(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units)
{
  // Protect Empty Units input
  if (camera_units->units.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Units is empty.");
    return;
  }

  // Camera Frame to Odom Frame Transform
  {
    geometry_msgs::msg::TransformStamped camera2odom_transform;
    try
    {
      camera2odom_transform =
        tf2_buffer_->lookupTransform(
          target_frame_,
          source_frame_,
          camera_units->header.stamp);
    }
    catch (const tf2::TransformException &ex)
    {
      RCLCPP_WARN(this->get_logger(), "TF2 Transform Failure: %s.", ex.what());
    }
    catch (...)
    {
      RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
    }
    // TODO: Move to bottom
    pub_camera2odom_->publish(camera2odom_transform);
  }
  
  // Camera Units to Odom Units
  {
    autoaim_sys_interfaces::msg::Units odom_units;
    odom_units.header.frame_id = target_frame_;
    odom_units.header.stamp = camera_units->header.stamp;

    for (int i = 0; i < 8; ++i)
    {
      const auto& camera_unit = camera_units->units.at(i);

      if (camera_unit.armors.empty()) continue;

      auto& odom_unit = odom_units.units.at(i);
      odom_unit.unit_type = camera_unit.unit_type;

      // convert camera frame to odom frame
      for (const auto& camera_armor : camera_unit.armors)
      {
        // Protect
        if (
        !std::isnormal(camera_armor.pose.position.x) ||
        !std::isnormal(camera_armor.pose.position.y) ||
        !std::isnormal(camera_armor.pose.position.z) ||
        !std::isnormal(camera_armor.pose.orientation.w) ||
        !std::isnormal(camera_armor.pose.orientation.x) ||
        !std::isnormal(camera_armor.pose.orientation.y) ||
        !std::isnormal(camera_armor.pose.orientation.z))
        {
          RCLCPP_WARN(this->get_logger(), "%s 's %s is not normal.", camera_unit.unit_type.c_str(), camera_armor.label.c_str());
          return;
        }

        // TODO: Check this
        // // 目标距离相机过近，超出预计焦距设定范围，目标虚焦，不信任
        // if (camera_armor.pose.position.x < 0.2)
        // {
        //   RCLCPP_WARN(this->get_logger(), "Target too Near.");
        //   return;
        // }
        autoaim_sys_interfaces::msg::Armor odom_armor;

        geometry_msgs::msg::PoseStamped camera_frame_pose;
        camera_frame_pose.header = camera_units->header;
        camera_frame_pose.pose = camera_armor.pose;

        geometry_msgs::msg::PoseStamped odom_frame_pose;
        odom_frame_pose.header.stamp = camera_units->header.stamp;
        odom_frame_pose.header.frame_id = target_frame_;

        try
        {
          tf2_buffer_->transform(camera_frame_pose, odom_frame_pose, target_frame_);
        }
        catch (const tf2::TransformException &ex)
        {
          RCLCPP_WARN(this->get_logger(), "TF2 Transform Failure: %s.", ex.what());
        }
        catch (...)
        {
          RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
        }

        for (const auto& camera_pose : camera_armor.ippe_poses)
        {
          geometry_msgs::msg::PoseStamped camera_frame_pose;
          camera_frame_pose.header = camera_units->header;
          camera_frame_pose.pose = camera_pose;

          geometry_msgs::msg::PoseStamped odom_frame_pose;
          odom_frame_pose.header.stamp = camera_units->header.stamp;
          odom_frame_pose.header.frame_id = target_frame_;

          try
          {
            tf2_buffer_->transform(camera_frame_pose, odom_frame_pose, target_frame_);
          }
          catch (const tf2::TransformException &ex)
          {
            RCLCPP_WARN(this->get_logger(), "TF2 Transform Failure: %s.", ex.what());
          }
          catch (...)
          {
            RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
          }

          odom_armor.ippe_poses.emplace_back(odom_frame_pose.pose);
        }

        for (const double err : camera_armor.ippe_reproj_errors)
        {
          odom_armor.ippe_reproj_errors.emplace_back(err);
        }

        odom_armor.label = camera_armor.label;
        odom_armor.size = camera_armor.size;
        odom_armor.pose = odom_frame_pose.pose;
        odom_unit.armors.emplace_back(odom_armor);
      }
    }
    
    if (odom_units.units.empty())
    {
      RCLCPP_WARN(this->get_logger(), "Odom Units is empty.");
      return;
    }
    
    pub_odom_units_->publish(odom_units);

    // Time Match Debug
    {
      double min_dist = std::numeric_limits<double>::max();
      int min_dist_index = -1;
      for (int i = 0; i < 8; ++i)
      {
        if (odom_units.units.at(i).armors.empty()) continue;

        const auto& odom_unit = odom_units.units.at(i);
        for (const auto& odom_armor : odom_unit.armors)
        {
          if (min_dist > odom_armor.pose.position.x)
          {
            min_dist = odom_armor.pose.position.x;
            min_dist_index = i;
          }
        }
      }
      if (min_dist_index == -1)
      {
        RCLCPP_WARN(this->get_logger(), "Get Min Dist Index Failed.");
        return;
      }
      const auto& min_dist_unit = odom_units.units.at(min_dist_index);
      if (min_dist_unit.armors.empty())
      {
        RCLCPP_WARN(this->get_logger(), "Min Dist Unit is empty.");
        return;
      }
      const auto& min_dist_armor = min_dist_unit.armors.at(0);

      std_msgs::msg::Float64 odom_yaw;
      std_msgs::msg::Float64 odom_pitch;
      const auto& p = min_dist_armor.pose.position;
      odom_yaw.data = rad2deg(
        std::atan2(p.y, p.x));
      odom_pitch.data = rad2deg(
        std::atan2(p.z, std::sqrt(p.x*p.x + p.y*p.y)));

      pub_debug_time_match_yaw_->publish(odom_yaw);
      pub_debug_time_match_pitch_->publish(odom_pitch);
    }
  }
}

void Coordinate::declareParams()
{
  try
  {
    using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
    using P = rclcpp::ParameterValue;

    const ParamsMap params{
      {"sub_camera_units_topic_name",           P("/autoaim/camera/units")},
      {"pub_odom_units_topic_name",             P("/autoaim/odom/units")},
      {"pub_camera2odom_topic_name",            P("/autoaim/transform/camera2odom")},
      {"pub_debug_time_match_yaw_topic_name",   P("/autoaim/debug/odom/yaw")},
      {"pub_debug_time_match_pitch_topic_name", P("/autoaim/debug/odom/pitch")},
      {"source_frame",                          P("camera_frame")},
      {"target_frame",                          P("odom_frame")},
    };

    declare_parameters("", params);
  }
  catch(const rclcpp::exceptions::UninitializedStaticallyTypedParameterException& e)
  {
    RCLCPP_ERROR(get_logger(), "Declare Params error: %s", e.what());
    exit(101);
  }
  
}

void Coordinate::loadParams()
{
  try
  {
    const auto params_name = list_parameters({}, 1).names;
    if (params_name.empty())
    {
      RCLCPP_ERROR(get_logger(), "No Parameters Loaded.");
      exit(101);
    }

    const auto show_params = get_parameters(params_name);

    for (const auto& param : show_params)
    {
      RCLCPP_INFO(get_logger(), "%s = %s", param.get_name().c_str(), param.value_to_string().c_str());
    }
  }
  catch(const rclcpp::exceptions::ParameterNotDeclaredException& e)
  {
    RCLCPP_ERROR(get_logger(), "Load Params error: %s", e.what());
    exit(101);
  }
}

} // namespace rm::transform


#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::transform::Coordinate)