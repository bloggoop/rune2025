#include "tracker_package/tracker_node.hpp"

namespace rm
{
TrackerNode::TrackerNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Tracker node start...");

  pub_odom_units_ =
    this->create_publisher<autoaim_sys_interfaces::msg::Units>(
      "/debug/odom_units",
      10);
  pub_odom_tracked_units_ =
    this->create_publisher<autoaim_sys_interfaces::msg::TrackedUnits>(
      "/tracker/tracked_units",
      10);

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
  // 订阅装甲板信息
  units_sub_.subscribe(this, kSubUnits_topicname_);
  tf2_filter_ =
      std::make_shared<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Units>>(
          units_sub_,
          *tf2_buffer_,
          "odom_frame",
          100,
          this->get_node_logging_interface(),
          this->get_node_clock_interface(),
          buffer_timeout);
  // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
  tf2_filter_->registerCallback(&TrackerNode::unitsCallback, this);

  pub_debug_yaw_ = this->create_publisher<std_msgs::msg::Float64>("/debug/odom/yaw", 10);
  pub_debug_pitch_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/odom/pitch", 10);

  declareParams();
  ArmorTracker::State initial_x;
  initial_x.x() = 0.0;
  initial_x.y() = 0.0;
  initial_x.z() = 0.0;
  initial_x.dx() = 0.0;
  initial_x.dy() = 0.0;
  initial_x.dz() = 0.0;
  const auto p_sigma_x = this->get_parameter("process_sigma_x").as_double();
  const auto p_sigma_y = this->get_parameter("process_sigma_y").as_double();
  const auto p_sigma_z = this->get_parameter("process_sigma_z").as_double();
  const auto m_sigma_x = this->get_parameter("measurement_sigma_x").as_double();
  const auto m_sigma_theta = this->get_parameter("measurement_sigma_theta").as_double();
  const auto m_sigma_phi = this->get_parameter("measurement_sigma_phi").as_double();

  for (auto& unit : units_)
  {
    unit.armor_tracker = std::make_shared<ArmorTracker>(ArmorTracker{initial_x, {p_sigma_x, p_sigma_y, p_sigma_z}, {m_sigma_x, m_sigma_theta, m_sigma_phi}});
  }

  // Debug Marker
  // https://docs.ros.org/en/noetic/api/visualization_msgs/html/msg/Marker.html
  small_armor_marker_.ns = "small_armors";
  small_armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  small_armor_marker_.scale.x = 0.03;
  small_armor_marker_.scale.y = 0.135;
  small_armor_marker_.scale.z = 0.125;
  small_armor_marker_.color.a = 1.0;
  small_armor_marker_.color.r = 1.0;
  small_armor_marker_.lifetime = rclcpp::Duration::from_seconds(1);
  big_armor_marker_.ns = "big_armors";
  big_armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  big_armor_marker_.scale.x = 0.03;
  big_armor_marker_.scale.y = 0.229;
  big_armor_marker_.scale.z = 0.125;
  big_armor_marker_.color.a = 1.0;
  big_armor_marker_.color.r = 1.0;
  big_armor_marker_.lifetime = rclcpp::Duration::from_seconds(1);
  point_marker_.ns = "points";
  point_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  point_marker_.scale.x = 0.1;
  point_marker_.scale.y = 0.1;
  point_marker_.scale.z = 0.1;
  point_marker_.color.g = 1.0;
  point_marker_.color.a = 1.0;
  point_marker_.lifetime = rclcpp::Duration::from_seconds(1);
  velocity_marker_.ns = "velocity";
  velocity_marker_.type = visualization_msgs::msg::Marker::ARROW;
  velocity_marker_.scale.x = 0.03;
  velocity_marker_.scale.y = 0.03;
  velocity_marker_.scale.z = 0.02;
  velocity_marker_.color.a = 1.0;
  velocity_marker_.color.b = 1.0;
  velocity_marker_.lifetime = rclcpp::Duration::from_seconds(1);
  type_text_.ns = "type";
  type_text_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  type_text_.scale.x = 0.3;
  type_text_.scale.y = 0.1;
  type_text_.scale.z = 0.1;
  type_text_.color.a = 1.0;
  type_text_.color.r = 1.0;
  type_text_.color.b = 1.0;
  type_text_.lifetime = rclcpp::Duration::from_seconds(1);

  pub_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/marker", 10);
}

void TrackerNode::unitsCallback(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& units)
{
  if (units->units.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Units is empty.");
    return;
  }

  for (auto& unit : units_ | std::ranges::views::filter([](const auto& unit){ return unit.target_status == TargetStatus::TRACK; }))
  {
    // 清除过期追踪器
    if ((static_cast<rclcpp::Time>(units->header.stamp) - unit.armor_tracker->time_stamp).seconds() > 400.0e-3)
    {
      RCLCPP_INFO(this->get_logger(), "Remove a lost AT: %lf", (static_cast<rclcpp::Time>(units->header.stamp) - unit.armor_tracker->time_stamp).seconds());
      unit.armor_tracker->target_status = TargetStatus::LOST;
      unit.target_status = TargetStatus::LOST;
      unit.armor_tracker->reset();
    }
  }

  // 构建变换
  geometry_msgs::msg::TransformStamped camera2odom_transform;
  geometry_msgs::msg::TransformStamped odom2camera_transform;
  try
  {    
    // 构造相机坐标系到惯性坐标系的旋转矩阵
    camera2odom_transform =
      tf2_buffer_->lookupTransform("odom_frame", "camera_frame", units->header.stamp);
    // 构造惯性坐标系到相机坐标系的旋转矩阵
    camera2odom_transform =
      tf2_buffer_->lookupTransform("camera_frame", "odom_frame", units->header.stamp);
  }
  catch (const tf2::TransformException &ex)
  {
    RCLCPP_WARN(this->get_logger(), "TF2 Transform Failure: %s.", ex.what());
  }
  catch (...)
  {
    RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
  }
  
  const Eigen::Quaterniond camera2odom_quaternion(
      camera2odom_transform.transform.rotation.w, camera2odom_transform.transform.rotation.x,
      camera2odom_transform.transform.rotation.y, camera2odom_transform.transform.rotation.z);
  const Eigen::Matrix3d camera2odom_rotation = camera2odom_quaternion.toRotationMatrix();

  // 构造惯性系下的Unit信息
  autoaim_sys_interfaces::msg::Units odom_units;

  odom_units.header.stamp = units->header.stamp;
  odom_units.header.frame_id = "odom_frame";
  for (int i = 0; i < 7; ++i)
  {
    const auto& camera_unit = units->units.at(i);

    auto& odom_unit = odom_units.units.at(i);
    odom_unit.unit_type = camera_unit.unit_type;
    // convert camera frame to odom frame
    for (const auto& camera_armor : camera_unit.armors)
    {
      // protect
      if (
      !std::isnormal(camera_armor.pose.position.x) ||
      !std::isnormal(camera_armor.pose.position.y) ||
      !std::isnormal(camera_armor.pose.position.z) ||
      !std::isnormal(camera_armor.pose.orientation.w) ||
      !std::isnormal(camera_armor.pose.orientation.x) ||
      !std::isnormal(camera_armor.pose.orientation.y) ||
      !std::isnormal(camera_armor.pose.orientation.z))
      {
        RCLCPP_WARN(this->get_logger(), "%s 's %s is not normal.", odom_unit.unit_type.c_str(), camera_armor.label.c_str());
        return;
      }

      // 目标距离相机过近，超出预计焦距设定范围，目标虚焦，不信任
      if (camera_armor.pose.position.x < 0.5)
      {
        RCLCPP_WARN(this->get_logger(), "Target too Near.");
        return;
      }

      geometry_msgs::msg::PoseStamped camera_frame_pose;
      camera_frame_pose.header = units->header;
      camera_frame_pose.pose = camera_armor.pose;

      geometry_msgs::msg::PoseStamped odom_frame_pose;
      odom_frame_pose.header.stamp = units->header.stamp;
      odom_frame_pose.header.frame_id = "odom_frame";

      try
      {
        tf2_buffer_->transform(camera_frame_pose, odom_frame_pose, "odom_frame");
      }
      catch (const tf2::TransformException &ex)
      {
        RCLCPP_WARN(this->get_logger(), "TF2 Transform Failure: %s.", ex.what());
      }
      catch (...)
      {
        RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
      }

      // 构建惯性系下装甲板
      autoaim_sys_interfaces::msg::Armor odom_armor;
      odom_armor.label = camera_armor.label;
      odom_armor.size = camera_armor.size;
      odom_armor.pose = odom_frame_pose.pose;
      odom_unit.armors.emplace_back(odom_armor);
    }
  }
  // 发布惯性系下单位
  pub_odom_units_->publish(odom_units);

  // Debug
  autoaim_sys_interfaces::msg::Units debug_odom_units;
  visualization_msgs::msg::MarkerArray marker_array;
  int marker_id = 0;
  for (int i = 0; i < 7; ++i)
  {
    const auto& odom_unit = odom_units.units.at(i);
    const auto& camera_unit_msg = units->units.at(i);
    auto& match_unit = units_.at(i);
    match_unit.unit_type = odom_unit.unit_type;

    // 使用四元数差值转轴角norm
    auto min_diff_armor = std::ranges::min_element(
      odom_unit.armors,
      [&match_unit,this](const auto& a1, const auto& a2)
      {
        tf2::Quaternion a1_q;
        tf2::Quaternion a2_q;
        tf2::convert(a1.pose.orientation, a1_q);
        tf2::convert(a2.pose.orientation, a2_q);
        const auto diff_1 = (match_unit.armor_tracker->last_odom_frame_q * a1_q.inverse()).getAngleShortestPath();
        const auto diff_2 = (match_unit.armor_tracker->last_odom_frame_q * a2_q.inverse()).getAngleShortestPath();
        // RCLCPP_INFO(this->get_logger(), "a1: %lf", diff_1);
        // RCLCPP_INFO(this->get_logger(), "a2: %lf", diff_2);
        return diff_1 < diff_2;
      });
    if (min_diff_armor == odom_unit.armors.end())
    {
      // RCLCPP_WARN(this->get_logger(), "No armor in %s.", odom_unit.unit_type.c_str());
      continue;
    }

    // 过滤异常信息
    tf2::Quaternion armor_q;
    tf2::convert(min_diff_armor->pose.orientation, armor_q);
    const auto diff = (match_unit.armor_tracker->last_odom_frame_q * armor_q.inverse()).getAngleShortestPath();
    // RCLCPP_WARN(this->get_logger(), "Diff %lf .", diff);
    if (diff > 1.4)
    {
      if (match_unit.armor_tracker->out_data_count++ > 20)
      {
        match_unit.armor_tracker->out_data_count = 0;
        match_unit.armor_tracker->reset();
        double test_time = ((units->header.stamp).nanosec - match_unit.armor_tracker->time_stamp.nanoseconds()) / 1.0e9;
        RCLCPP_WARN(this->get_logger(), "Reset AT: %lf s", test_time);
        tf2::convert(min_diff_armor->pose.orientation, match_unit.armor_tracker->last_odom_frame_q);
      }
      continue;
    }

    // // Debug Marker
    // for (const auto& odom_armor : odom_unit.armors)
    // {
    //   marker_id++;
    //   big_armor_marker_.header = units->header;
    //   small_armor_marker_.header = units->header;
    //   point_marker_.header = units->header;
    //   velocity_marker_.header = units->header;
    //   type_text_.header = units->header;
    //   visualization_msgs::msg::Marker& armor_marker = odom_armor.size == "Small" ? small_armor_marker_ : big_armor_marker_;
    //   armor_marker.action = visualization_msgs::msg::Marker::ADD;
    //   armor_marker.id = marker_id;
    //   armor_marker.pose = odom_armor.pose;
    //   type_text_.action = visualization_msgs::msg::Marker::ADD;
    //   type_text_.pose = odom_armor.pose;
    //   type_text_.text = odom_armor.label;
    //   type_text_.id = marker_id;
    //   marker_array.markers.emplace_back(armor_marker);
    //   marker_array.markers.emplace_back(type_text_);
    // }

    // 时间对齐 Debug
    {
      autoaim_sys_interfaces::msg::Armor odom_armor;
      odom_armor.label = min_diff_armor->label;
      odom_armor.size = min_diff_armor->size;
      odom_armor.pose = min_diff_armor->pose;
      debug_odom_units.units.at(i).armors.emplace_back(odom_armor);

      std_msgs::msg::Float64 odom_yaw;
      std_msgs::msg::Float64 odom_pitch;
      odom_yaw.data = std::atan2(odom_armor.pose.position.y, odom_armor.pose.position.x) / M_PI * 180.0;
      odom_pitch.data = std::atan2(odom_armor.pose.position.z, std::sqrt(odom_armor.pose.position.x*odom_armor.pose.position.x + odom_armor.pose.position.y*odom_armor.pose.position.y)) / M_PI * 180.0;

      pub_debug_yaw_->publish(odom_yaw);
      pub_debug_pitch_->publish(odom_pitch);
    }

    // RCLCPP_INFO(this->get_logger(), "AT size: %ld", match_unit.armor_trackers.size());
    // 单位丢失处理(无有效跟踪器)
    // 第一次输入
    if (match_unit.armor_tracker->target_status == TargetStatus::LOST)
    {
      // 初始化装甲板跟踪器
      ArmorTracker::State initial_x;
      initial_x.x() = min_diff_armor->pose.position.x;
      initial_x.y() = min_diff_armor->pose.position.y;
      initial_x.z() = min_diff_armor->pose.position.z;
      initial_x.dx() = 0.0;
      initial_x.dy() = 0.0;
      initial_x.dz() = 0.0;
      const auto p_sigma_x = this->get_parameter("process_sigma_x").as_double();
      const auto p_sigma_y = this->get_parameter("process_sigma_y").as_double();
      const auto p_sigma_z = this->get_parameter("process_sigma_z").as_double();
      const auto m_sigma_x = this->get_parameter("measurement_sigma_x").as_double();
      const auto m_sigma_theta = this->get_parameter("measurement_sigma_theta").as_double();
      const auto m_sigma_phi = this->get_parameter("measurement_sigma_phi").as_double();

      match_unit.unit_type = min_diff_armor->label;
      match_unit.target_status = TargetStatus::TRACK;
      RCLCPP_INFO(this->get_logger(), "Make shared.");
      match_unit.armor_tracker->lkf->init(initial_x);
      match_unit.armor_tracker->updateNoise({p_sigma_x, p_sigma_y, p_sigma_z}, {m_sigma_x, m_sigma_theta, m_sigma_phi});
      match_unit.armor_tracker->label = min_diff_armor->label;
      match_unit.armor_tracker->size = min_diff_armor->size;
      match_unit.armor_tracker->time_stamp = odom_units.header.stamp;
      match_unit.armor_tracker->target_status = TargetStatus::TRACK;

      continue;
    }

    // measure update
    ArmorTracker::PositionMeasurement positionMeasurement;

    // TODO: 清除石山
    geometry_msgs::msg::PointStamped camera_frame_point;
    geometry_msgs::msg::PointStamped odom_frame_point;
    odom_frame_point.header = odom2camera_transform.header;
    tf2::doTransform(odom_frame_point, camera_frame_point, odom2camera_transform);
    positionMeasurement.x() = min_diff_armor->pose.position.x;
    positionMeasurement.y() = min_diff_armor->pose.position.y;
    positionMeasurement.z() = min_diff_armor->pose.position.z;
    positionMeasurement.camera_frame_position()[0] = camera_frame_point.point.x;
    positionMeasurement.camera_frame_position()[1] = camera_frame_point.point.y;
    positionMeasurement.camera_frame_position()[2] = camera_frame_point.point.z;
    positionMeasurement.rot_camera2odom() = camera2odom_rotation;

    auto dt = (static_cast<rclcpp::Time>(odom_units.header.stamp) - match_unit.armor_tracker->time_stamp).to_chrono<std::chrono::microseconds>();
    match_unit.armor_tracker->time_stamp = odom_units.header.stamp;

    // Kalman 更新
    const auto p_sigma_x = this->get_parameter("process_sigma_x").as_double();
    const auto p_sigma_y = this->get_parameter("process_sigma_y").as_double();
    const auto p_sigma_z = this->get_parameter("process_sigma_z").as_double();
    const auto m_sigma_x = this->get_parameter("measurement_sigma_x").as_double();
    const auto m_sigma_theta = this->get_parameter("measurement_sigma_theta").as_double();
    const auto m_sigma_phi = this->get_parameter("measurement_sigma_phi").as_double();
    match_unit.armor_tracker->updateNoise(
      {p_sigma_x, p_sigma_y, p_sigma_z}, 
      {m_sigma_x, m_sigma_theta, m_sigma_phi});
    match_unit.armor_tracker->update(dt, positionMeasurement);
    tf2::convert(min_diff_armor->pose.orientation, match_unit.armor_tracker->last_odom_frame_q);
    match_unit.armor_tracker->target_status = TargetStatus::TRACK;
    match_unit.target_status = TargetStatus::TRACK;
    if (!match_unit.armor_tracker->is_normal())
    {
      RCLCPP_INFO(this->get_logger(), "match armor is not normal, reset.");
      match_unit.armor_tracker->reset();
      continue;
    }

    // debug_odom_units.header = units->header;
    // pub_odom_units_->publish(debug_odom_units);

    // Markers Debug
    int marker_id2 = 0;
    int all_lost = 0;
    for (const auto& unit : units_)
    {
      if (unit.armor_tracker->target_status == TargetStatus::LOST)
      {
        ++all_lost;
      }
      else
      {
        ++marker_id2;
        point_marker_.action = visualization_msgs::msg::Marker::ADD;
        const auto& state = unit.armor_tracker->lkf->getState();
        point_marker_.pose.position.x = state.x();
        point_marker_.pose.position.y = state.y();
        point_marker_.pose.position.z = state.z();
        point_marker_.id = marker_id2;

        velocity_marker_.action = visualization_msgs::msg::Marker::ADD;
        velocity_marker_.points.clear();
        velocity_marker_.points.emplace_back(point_marker_.pose.position);
        geometry_msgs::msg::Point arrow_end = point_marker_.pose.position;
        arrow_end.x += state.dx();
        arrow_end.y += state.dy();
        arrow_end.z += state.dz();
        velocity_marker_.points.emplace_back(arrow_end);
        velocity_marker_.id = marker_id2;
        marker_array.markers.emplace_back(point_marker_);
        marker_array.markers.emplace_back(velocity_marker_);
      }
      pub_markers_->publish(marker_array);
    }
    if (all_lost >= 8)
    {
      RCLCPP_INFO(this->get_logger(), "All lost");
      point_marker_.action = visualization_msgs::msg::Marker::DELETE;
      velocity_marker_.action = visualization_msgs::msg::Marker::DELETE;
      marker_array.markers.emplace_back(point_marker_);
      marker_array.markers.emplace_back(velocity_marker_);
    }

    // 构造发布message
    autoaim_sys_interfaces::msg::TrackedUnits tracked_units_msg;
    // 遍历八个单位
    for (int i = 0; i < 7; ++i)
    {
      const auto& match_unit = units_.at(i);
      auto& match_unit_msg = tracked_units_msg.tracked_units.at(i);
      if (match_unit.target_status == TargetStatus::LOST)
      {
        continue;
      }
      
      autoaim_sys_interfaces::msg::TrackedUnit tracked_unit_msg;
      tracked_unit_msg.header.stamp = units->header.stamp;
      tracked_unit_msg.unit_type = match_unit.unit_type;
      tracked_unit_msg.is_tracked = true;

      autoaim_sys_interfaces::msg::TrackedArmor tracked_armor_msg;
      const auto& tracked_AT = match_unit.armor_tracker;
      tracked_armor_msg.label = tracked_AT->label;
      tracked_armor_msg.size = tracked_AT->size;
      const ArmorTracker::State & state = tracked_AT->lkf->getState();
      tracked_armor_msg.target_state.x  = state.x();
      tracked_armor_msg.target_state.dx = state.dx();
      tracked_armor_msg.target_state.y  = state.y();
      tracked_armor_msg.target_state.dy = state.dy();
      tracked_armor_msg.target_state.z  = state.z();
      tracked_armor_msg.target_state.dz = state.dz();
      tracked_unit_msg.tracked_armor = tracked_armor_msg;

      match_unit_msg = tracked_unit_msg;
    }

    pub_odom_tracked_units_->publish(tracked_units_msg);

    pub_markers_->publish(marker_array);
  }
}
}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::TrackerNode)
