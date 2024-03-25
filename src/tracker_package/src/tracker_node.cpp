#include "tracker_package/tracker_node.hpp"

namespace rm
{
TrackerNode::TrackerNode(const rclcpp::NodeOptions & options)
: Node("tracker_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Tracker node start...");

  pub_odom_armors_ =
    this->create_publisher<autoaim_sys_interfaces::msg::Armors>(
      "/debug/tracker",
      10);
  pub_odom_units_ =
    this->create_publisher<autoaim_sys_interfaces::msg::Units>(
      "/tracker/units",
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
  armor_sub_.subscribe(this, kSubArmors_topicname_);
  tf2_filter_ =
      std::make_shared<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Armors>>(
          armor_sub_,
          *tf2_buffer_,
          "odom_frame",
          100,
          this->get_node_logging_interface(),
          this->get_node_clock_interface(),
          buffer_timeout);
  // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
  tf2_filter_->registerCallback(&TrackerNode::armorsCallback, this);

  pub_debug_yaw_ = this->create_publisher<std_msgs::msg::Float64>("/debug/odom/yaw", 10);
  pub_debug_pitch_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/odom/pitch", 10);

  this->declare_parameter("timestamp_offset", 1.5);
  this->declare_parameter("process_sigma_x", 0.0);
  this->declare_parameter("process_sigma_y", 0.0);
  this->declare_parameter("process_sigma_z", 0.0);
  this->declare_parameter("measurement_sigma_x", 0.0);
  this->declare_parameter("measurement_sigma_theta", 0.0);
  this->declare_parameter("measurement_sigma_phi", 0.0);


  State initial_x;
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

void TrackerNode::armorsCallback(const autoaim_sys_interfaces::msg::Armors::ConstSharedPtr& armors)
{
  if (armors->armors.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Armors is empty.");
    return;
  }

  for (auto& unit : units_ | std::ranges::views::filter([](const auto& unit){ return unit.target_status == TargetStatus::TRACK; }))
  {
    // 清除过期追踪器
    if ((static_cast<rclcpp::Time>(armors->header.stamp) - unit.armor_tracker->time_stamp).seconds() > 4000.0e-3)
    {
      RCLCPP_INFO(this->get_logger(), "Remove a lost AT: %lf", (static_cast<rclcpp::Time>(armors->header.stamp) - unit.armor_tracker->time_stamp).seconds());
      unit.armor_tracker->target_status = TargetStatus::LOST;
      unit.target_status = TargetStatus::LOST;
      unit.armor_tracker->reset();
    }
  }
  //Debug
  autoaim_sys_interfaces::msg::Armors odom_armors;

  visualization_msgs::msg::MarkerArray marker_array;
  int marker_id = 0;
  for (const auto& armor_msg : armors->armors)
  {
    if (
      !std::isnormal(armor_msg.pose.position.x) ||
      !std::isnormal(armor_msg.pose.position.y) ||
      !std::isnormal(armor_msg.pose.position.z) ||
      !std::isnormal(armor_msg.pose.orientation.w) ||
      !std::isnormal(armor_msg.pose.orientation.x) ||
      !std::isnormal(armor_msg.pose.orientation.y) ||
      !std::isnormal(armor_msg.pose.orientation.z))
    {
      RCLCPP_INFO(this->get_logger(), "Input is not normal.");
      continue;
    }
    geometry_msgs::msg::PoseStamped odom_frame_pose;
    geometry_msgs::msg::PoseStamped camera_frame_pose;
    camera_frame_pose.header.stamp = armors->header.stamp;
    camera_frame_pose.header = armors->header;

    camera_frame_pose.pose = armor_msg.pose;
    odom_frame_pose.header.stamp = armors->header.stamp;
    odom_frame_pose.header.frame_id = "odom_frame";

    Eigen::Matrix3d camera2odom_rotation;
    try
    {
      tf2_buffer_->transform(camera_frame_pose, odom_frame_pose, "odom_frame");
      // 构造相机坐标系到惯性坐标系的旋转矩阵
      const geometry_msgs::msg::TransformStamped camera2odom_transform =
        tf2_buffer_->lookupTransform("odom_frame", "camera_frame", camera_frame_pose.header.stamp);
      const Eigen::Quaterniond camera2odom_quaternion(
        camera2odom_transform.transform.rotation.w, camera2odom_transform.transform.rotation.x,
        camera2odom_transform.transform.rotation.y, camera2odom_transform.transform.rotation.z);
      camera2odom_rotation = camera2odom_quaternion.toRotationMatrix();
    }
    catch (const tf2::TransformException &ex)
    {
      RCLCPP_WARN(this->get_logger(), "Failure: %s.", ex.what());
    }
    catch (...)
    {
      RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
    }

    // Debug Marker
    {
      marker_id++;
      big_armor_marker_.header = odom_frame_pose.header;
      small_armor_marker_.header = odom_frame_pose.header;
      point_marker_.header = odom_frame_pose.header;
      velocity_marker_.header = odom_frame_pose.header;
      type_text_.header = odom_frame_pose.header;
      visualization_msgs::msg::Marker& armor_marker = armor_msg.size == "Small" ? small_armor_marker_ : big_armor_marker_;
      armor_marker.action = visualization_msgs::msg::Marker::ADD;
      armor_marker.id = marker_id;
      armor_marker.pose = odom_frame_pose.pose;
      type_text_.action = visualization_msgs::msg::Marker::ADD;
      type_text_.pose = odom_frame_pose.pose;
      type_text_.text = armor_msg.label;
      type_text_.id = marker_id;
      marker_array.markers.emplace_back(armor_marker);
      marker_array.markers.emplace_back(type_text_);
    }

    // Debug
    {
      autoaim_sys_interfaces::msg::Armor odom_armor;
      odom_armor.label = armor_msg.label;
      odom_armor.size = armor_msg.size;
      odom_armor.pose = odom_frame_pose.pose;
      odom_armors.armors.emplace_back(odom_armor);

      std_msgs::msg::Float64 odom_yaw;
      std_msgs::msg::Float64 odom_pitch;
      odom_yaw.data = std::atan2(odom_armor.pose.position.y, odom_armor.pose.position.x) / M_PI * 180.0;
      odom_pitch.data = std::atan2(odom_armor.pose.position.z, std::sqrt(odom_armor.pose.position.x*odom_armor.pose.position.x + odom_armor.pose.position.y*odom_armor.pose.position.y)) / M_PI * 180.0;

      pub_debug_yaw_->publish(odom_yaw);
      pub_debug_pitch_->publish(odom_pitch);
    }

    // 按照label匹配单位
    auto& match_unit = units_.at(label_2_index.at(armor_msg.label));
    // RCLCPP_INFO(this->get_logger(), "AT size: %ld", match_unit.armor_trackers.size());
    // 单位丢失处理(无有效跟踪器)
    // 第一次输入
    if (match_unit.armor_tracker->target_status == TargetStatus::LOST)
    {
      // 初始化装甲板跟踪器
      State initial_x;
      initial_x.x() = odom_frame_pose.pose.position.x;
      initial_x.y() = odom_frame_pose.pose.position.y;
      initial_x.z() = odom_frame_pose.pose.position.z;
      initial_x.dx() = 0.0;
      initial_x.dy() = 0.0;
      initial_x.dz() = 0.0;
      const auto p_sigma_x = this->get_parameter("process_sigma_x").as_double();
      const auto p_sigma_y = this->get_parameter("process_sigma_y").as_double();
      const auto p_sigma_z = this->get_parameter("process_sigma_z").as_double();
      const auto m_sigma_x = this->get_parameter("measurement_sigma_x").as_double();
      const auto m_sigma_theta = this->get_parameter("measurement_sigma_theta").as_double();
      const auto m_sigma_phi = this->get_parameter("measurement_sigma_phi").as_double();

      match_unit.unit_type = armor_msg.label;
      match_unit.target_status = TargetStatus::TRACK;
      RCLCPP_INFO(this->get_logger(), "Make shared.");
      match_unit.armor_tracker->lkf->init(initial_x);
      match_unit.armor_tracker->updateNoise({p_sigma_x, p_sigma_y, p_sigma_z}, {m_sigma_x, m_sigma_theta, m_sigma_phi});
      match_unit.armor_tracker->label = armor_msg.label;
      match_unit.armor_tracker->size = armor_msg.size;
      match_unit.armor_tracker->time_stamp = armors->header.stamp;
      match_unit.armor_tracker->target_status = TargetStatus::TRACK;

      continue;
    }
    auto match_armor_tracker = match_unit.armor_tracker;
    // 判断匹配到的ArmorTracker是否正常
    const auto match_dt = (static_cast<rclcpp::Time>(armors->header.stamp) - match_armor_tracker->time_stamp).to_chrono<std::chrono::microseconds >();
    const auto match_predict = match_armor_tracker->system_model->f(match_armor_tracker->lkf->getState(), match_dt);
    const auto dist = dist3D(odom_frame_pose.pose.position, match_predict);
    if (dist > odom_frame_pose.pose.position.x * 10.0 && 0)
    {
      // RCLCPP_INFO(this->get_logger(), "Dist out: %lf", dist);
      // RCLCPP_INFO(this->get_logger(), "Dist range: %lf", odom_frame_pose.pose.position.x * 1.0);
      if (100 > match_armor_tracker->out_data_count++ || 1)
      {
        continue;
      }

      RCLCPP_INFO(this->get_logger(), "Reset AT.");
      match_armor_tracker->out_data_count = 0;

      // 构建新装甲板跟踪器
      State initial_x;
      initial_x.x() = odom_frame_pose.pose.position.x;
      initial_x.y() = odom_frame_pose.pose.position.y;
      initial_x.z() = odom_frame_pose.pose.position.z;
      initial_x.dx() = 0.0;
      initial_x.dy() = 0.0;
      initial_x.dz() = 0.0;
      const auto p_sigma_x = this->get_parameter("process_sigma_x").as_double();
      const auto p_sigma_y = this->get_parameter("process_sigma_y").as_double();
      const auto p_sigma_z = this->get_parameter("process_sigma_z").as_double();
      const auto m_sigma_x = this->get_parameter("measurement_sigma_x").as_double();
      const auto m_sigma_theta = this->get_parameter("measurement_sigma_theta").as_double();
      const auto m_sigma_phi = this->get_parameter("measurement_sigma_phi").as_double();

      match_unit.armor_tracker->lkf->init(initial_x);
      match_unit.armor_tracker->updateNoise({p_sigma_x, p_sigma_y, p_sigma_z}, {m_sigma_x, m_sigma_theta, m_sigma_phi});
      match_unit.armor_tracker->label = armor_msg.label;
      match_unit.armor_tracker->size = armor_msg.size;
      match_unit.armor_tracker->time_stamp = armors->header.stamp;
      match_unit.armor_tracker->target_status = TargetStatus::TRACK;
      continue;
    }

    // measure update
    PositionMeasurement positionMeasurement;
    positionMeasurement.x() = odom_frame_pose.pose.position.x;
    positionMeasurement.y() = odom_frame_pose.pose.position.y;
    positionMeasurement.z() = odom_frame_pose.pose.position.z;
    positionMeasurement.camera_frame_position()[0] = camera_frame_pose.pose.position.x;
    positionMeasurement.camera_frame_position()[1] = camera_frame_pose.pose.position.y;
    positionMeasurement.camera_frame_position()[2] = camera_frame_pose.pose.position.z;
    positionMeasurement.rot_camera2odom() = camera2odom_rotation;

    auto dt = (static_cast<rclcpp::Time>(armors->header.stamp) - match_armor_tracker->time_stamp).to_chrono<std::chrono::microseconds>();
    match_armor_tracker->time_stamp = armors->header.stamp;

    // Kalman 更新
    const auto p_sigma_x = this->get_parameter("process_sigma_x").as_double();
    const auto p_sigma_y = this->get_parameter("process_sigma_y").as_double();
    const auto p_sigma_z = this->get_parameter("process_sigma_z").as_double();
    const auto m_sigma_x = this->get_parameter("measurement_sigma_x").as_double();
    const auto m_sigma_theta = this->get_parameter("measurement_sigma_theta").as_double();
    const auto m_sigma_phi = this->get_parameter("measurement_sigma_phi").as_double();
    match_armor_tracker->updateNoise(
      {p_sigma_x, p_sigma_y, p_sigma_z}, 
      {m_sigma_x, m_sigma_theta, m_sigma_phi});
    match_armor_tracker->update(dt, positionMeasurement);
    match_armor_tracker->is_updated = true;
    match_armor_tracker->target_status = TargetStatus::TRACK;
    match_unit.target_status = TargetStatus::TRACK;
    if (!match_armor_tracker->is_normal())
    {
      RCLCPP_INFO(this->get_logger(), "match armor is not normal, delete.");
      match_armor_tracker->reset();
      continue;
    }
//    auto toString = [&](const Eigen::MatrixXd & mat)
//    {
//        std::stringstream ss;
//        ss << mat;
//        return ss.str();
//    };
    //RCLCPP_INFO(this->get_logger(), "lkf cov: \n%s", toString(match_armor->lkf->getCovariance()).c_str());
  }

  odom_armors.header = armors->header;
  pub_odom_armors_->publish(odom_armors);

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

  // 构造message
  autoaim_sys_interfaces::msg::Units units_msg;
  auto tracked_units = units_
  | std::ranges::views::filter([](const Unit& unit){ return TargetStatus::TRACK == unit.target_status; });
  for (const auto& unit : tracked_units)
  {
    autoaim_sys_interfaces::msg::Unit unit_msg;
    unit_msg.header.stamp = armors->header.stamp;
  
    autoaim_sys_interfaces::msg::Armor tracked_armor_msg;
    unit_msg.is_track = 1;
    unit_msg.unit_type = unit.unit_type;
    const auto& tracked_AT = unit.armor_tracker;
    tracked_armor_msg.label = tracked_AT->label;
    tracked_armor_msg.size = tracked_AT->size;
    const State & state = tracked_AT->lkf->getState();
    tracked_armor_msg.target_state.x  = state.x();
    tracked_armor_msg.target_state.dx = state.dx();
    tracked_armor_msg.target_state.y  = state.y();
    tracked_armor_msg.target_state.dy = state.dy();
    tracked_armor_msg.target_state.z  = state.z();
    tracked_armor_msg.target_state.dz = state.dz();
    unit_msg.armor = tracked_armor_msg;
    
    units_msg.units.emplace_back(unit_msg);
  }
  pub_odom_units_->publish(units_msg);

  pub_markers_->publish(marker_array);
}
}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::TrackerNode)
