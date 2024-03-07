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

  this->declare_parameter("timestamp_offset", 1.5);
  this->declare_parameter("process_sigma_x", 0.0);
  this->declare_parameter("process_sigma_y", 0.0);
  this->declare_parameter("process_sigma_z", 0.0);
  this->declare_parameter("measurement_sigma_x", 0.0);
  this->declare_parameter("measurement_sigma_theta", 0.0);
  this->declare_parameter("measurement_sigma_phi", 0.0);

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

void TrackerNode::armorsCallback(const autoaim_sys_interfaces::msg::Armors::ConstSharedPtr & armors)
{
  if (armors->armors.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Armors is empty.");
    return;
  }
  const rclcpp::Time now_time_stamp = armors->header.stamp;

  //Debug
  autoaim_sys_interfaces::msg::Armors odom_armors;

  visualization_msgs::msg::MarkerArray marker_array;
  int marker_id = 0;
  for (const auto & armor_msg : armors->armors)
  {
    geometry_msgs::msg::PoseStamped odom_frame_pose;
    geometry_msgs::msg::PoseStamped camera_frame_pose;
    camera_frame_pose.header.stamp = armors->header.stamp;
    camera_frame_pose.header = armors->header;
    const double time_offset = this->get_parameter("timestamp_offset").as_double();
  
//    camera_frame_pose.header.stamp.nanosec += time_offset * 1000000;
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
      RCLCPP_WARN(this->get_logger(), "Failure %s\n", ex.what());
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

    // TODO:之后删掉这个抽象操作，统一单位
    odom_frame_pose.pose.position.x *= 1000.0;
    odom_frame_pose.pose.position.y *= 1000.0;
    odom_frame_pose.pose.position.z *= 1000.0;


    // Debug
    autoaim_sys_interfaces::msg::Armor odom_armor;
    odom_armor.label = armor_msg.label;
    odom_armor.size = armor_msg.size;
    odom_armor.pose = odom_frame_pose.pose;
    odom_armors.armors.emplace_back(odom_armor);

    // 清除过期追踪器
    for (auto & unit : units_)
    {
      std::ranges::remove_if(
        unit.armor_trackers,
        [&now_time_stamp](const ArmorTracker & armor_tracker)
        {
          return (now_time_stamp - armor_tracker.time_stamp).nanoseconds() > 40 * 1000000; // 40ms
        });

      if (unit.armor_trackers.empty()) unit.target_status = TargetStatus::LOST;
    }

    // 按照label匹配单位
    auto & match_unit = units_[label_2_index.at(armor_msg.label)];

    // 单位丢失处理
    if (TargetStatus::LOST == match_unit.target_status)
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

      ArmorTracker armor_tracker(initial_x, {p_sigma_x, p_sigma_y, p_sigma_z}, {m_sigma_x, m_sigma_theta, m_sigma_phi});
      armor_tracker.label = armor_msg.label;
      armor_tracker.size = armor_msg.size;
      armor_tracker.time_stamp = armors->header.stamp;
      match_unit.unit_type = armor_msg.label;
      match_unit.target_status = TargetStatus::TRACK;
      match_unit.armor_trackers.push_back(armor_tracker);

      continue;
    }

    // 反向搜索已存在的装甲板跟踪器
    const auto match_armor =
      std::ranges::find_if(
        match_unit.armor_trackers,
        [&armor_msg, &now_time_stamp, this](const ArmorTracker & armor)
        {
          // TODO: 此处为简单异常速度筛选，后续更换为"卡方检验"
          const auto dt = (now_time_stamp - armor.time_stamp).to_chrono<std::chrono::milliseconds>();
          const auto predict_state = armor.system_model->f(armor.lkf->getState(), dt);

          const auto dist_x = predict_state.x() - armor_msg.pose.position.x;
          const auto v_x = dist_x / static_cast<double>(dt.count()) / 1000.0;
          const auto dist_y = predict_state.y() - armor_msg.pose.position.y;
          const auto v_y = dist_y / static_cast<double>(dt.count()) / 1000.0;
          const auto dist_z = predict_state.z() - armor_msg.pose.position.z;
          const auto v_z = dist_z / static_cast<double>(dt.count()) / 1000.0;

          const auto v = std::sqrt(v_x*v_x + v_y*v_y + v_z*v_z);
          const auto filter_v =
            std::sqrt(
              predict_state.dx() * predict_state.dx() +
              predict_state.dy() * predict_state.dy() +
              predict_state.dz() * predict_state.dz());

          return 10 * 1000 > std::abs(filter_v - v);
        });

    // 未匹配到已存在的装甲板跟踪器
    if (match_unit.armor_trackers.cend() == match_armor)
    {
      // 识别器最多同时识别两个装甲板
      if (match_unit.armor_trackers.size() >= 2)
      {
        // 删除最早装甲板
        match_unit.armor_trackers.pop_front();
      }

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
      ArmorTracker armor_tracker(initial_x, {p_sigma_x, p_sigma_y, p_sigma_z}, {m_sigma_x, m_sigma_theta, m_sigma_phi});

      armor_tracker.label = armor_msg.label;
      armor_tracker.size = armor_msg.size;
      armor_tracker.time_stamp = armors->header.stamp;
      match_unit.armor_trackers.push_back(armor_tracker);

      continue;
    }

     // 量测矩阵
    PositionMeasurement positionMeasurement;
    positionMeasurement.x() = odom_frame_pose.pose.position.x;
    positionMeasurement.y() = odom_frame_pose.pose.position.y;
    positionMeasurement.z() = odom_frame_pose.pose.position.z;
    positionMeasurement.rot_camera2odom() = camera2odom_rotation;

    auto dt = (now_time_stamp - match_armor->time_stamp).to_chrono<std::chrono::milliseconds>();
    match_armor->time_stamp = now_time_stamp;

    // 更新噪声协方差矩阵控制变量
    const auto p_sigma_x = this->get_parameter("process_sigma_x").as_double();
    const auto p_sigma_y = this->get_parameter("process_sigma_y").as_double();
    const auto p_sigma_z = this->get_parameter("process_sigma_z").as_double();
    const auto m_sigma_x = this->get_parameter("measurement_sigma_x").as_double();
    const auto m_sigma_theta = this->get_parameter("measurement_sigma_theta").as_double();
    const auto m_sigma_phi = this->get_parameter("measurement_sigma_phi").as_double();
    match_armor->system_model->setNoise({p_sigma_x, p_sigma_y, p_sigma_z});
    match_armor->position_measurement_model->setNoise({m_sigma_x, m_sigma_theta, m_sigma_phi});

    match_armor->lkf->predict(*match_armor->system_model, dt);
    match_armor->lkf->update(*match_armor->position_measurement_model, positionMeasurement);
    auto toString = [&](const Eigen::MatrixXd & mat)
    {
        std::stringstream ss;
        ss << mat;
        return ss.str();
    };
    //RCLCPP_INFO(this->get_logger(), "lkf cov: \n%s", toString(match_armor->lkf->getCovariance()).c_str());
  }

  odom_armors.header = armors->header;
  pub_odom_armors_->publish(odom_armors);

  int marker_id2 = 0;
  for (const auto& unit : units_)
  {
    if (unit.target_status == TargetStatus::LOST && 0)
    {
      // armor_marker_.action = visualization_msgs::msg::Marker::DELETE;
      point_marker_.action = visualization_msgs::msg::Marker::DELETE;
      velocity_marker_.action = visualization_msgs::msg::Marker::DELETE;
      marker_array.markers.emplace_back(point_marker_);
      marker_array.markers.emplace_back(velocity_marker_);
      pub_markers_->publish(marker_array);
    }
    else
    {
      for (const auto& armor_tracker : unit.armor_trackers)
      {
        if (armor_tracker.target_status == TargetStatus::LOST)
        {
          point_marker_.action = visualization_msgs::msg::Marker::DELETE;
          velocity_marker_.action = visualization_msgs::msg::Marker::DELETE;
          marker_array.markers.emplace_back(point_marker_);
          marker_array.markers.emplace_back(velocity_marker_);
        }
        else
        {
          ++marker_id2;
          point_marker_.action = visualization_msgs::msg::Marker::ADD;
          const auto & state = armor_tracker.lkf->getState();
          point_marker_.pose.position.x = state.x() / 1000.0;
          point_marker_.pose.position.y = state.y() / 1000.0;
          point_marker_.pose.position.z = state.z() / 1000.0;
          point_marker_.id = marker_id2;

          velocity_marker_.action = visualization_msgs::msg::Marker::ADD;
          velocity_marker_.points.clear();
          velocity_marker_.points.emplace_back(point_marker_.pose.position);
          geometry_msgs::msg::Point arrow_end = point_marker_.pose.position;
          arrow_end.x += state.dx() / 100.0;
          arrow_end.y += state.dy() / 100.0;
          arrow_end.z += state.dz() / 100.0;
          velocity_marker_.points.emplace_back(arrow_end);
          velocity_marker_.id = marker_id2;
          marker_array.markers.emplace_back(point_marker_);
          marker_array.markers.emplace_back(velocity_marker_);
        }
        pub_markers_->publish(marker_array);
      }
    }

  }
    ++marker_id2;

  // 构造message
  autoaim_sys_interfaces::msg::Units units_msg;
  auto tracked_units =
    units_ | std::ranges::views::filter([](const Unit & unit){ return unit.target_status == TargetStatus::TRACK;});
  for (const auto & unit : tracked_units)
  {
    autoaim_sys_interfaces::msg::Unit unit_msg;
    unit_msg.header.stamp = now_time_stamp;
    unit_msg.is_track = unit.target_status == TargetStatus::TRACK;
    unit_msg.unit_type = unit.unit_type;

    auto tracked_armors_msg =
      unit.armor_trackers
      | std::ranges::views::filter(
        [](const ArmorTracker & armor)
          {
            return armor.target_status == TargetStatus::TRACK;
          })
      | std::ranges::views::transform(
        [](const ArmorTracker & armor)
          {
            autoaim_sys_interfaces::msg::Armor armor_msg;
            armor_msg.label = armor.label;
            armor_msg.size = armor.size;
            const State & state = armor.lkf->getState();
            armor_msg.target_state.x  = state.x();
            armor_msg.target_state.dx = state.dx();
            armor_msg.target_state.y  = state.y();
            armor_msg.target_state.dy = state.dy();
            armor_msg.target_state.z  = state.z();
            armor_msg.target_state.dz = state.dz();
            return armor_msg;
          });
    for (const auto & tracked_armor_msg : tracked_armors_msg)
    {
      unit_msg.armors.emplace_back(tracked_armor_msg);
    }
    units_msg.units.emplace_back(unit_msg);
  }

  pub_markers_->publish(marker_array);
  pub_odom_units_->publish(units_msg);
}

}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::TrackerNode)
