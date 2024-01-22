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

  this->declare_parameter("timestamp_offset", 1.0);
  this->declare_parameter("process_sigma_x", 0.0);
  this->declare_parameter("process_sigma_y", 0.0);
  this->declare_parameter("process_sigma_z", 0.0);
  this->declare_parameter("measurement_sigma_x", 0.0);
  this->declare_parameter("measurement_sigma_theta", 0.0);
  this->declare_parameter("measurement_sigma_phi", 0.0);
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
  /*
   * 现在获取了一些装甲板，对其进行分类
   * 可以先按照数字识别和装甲板尺寸，建立匹配表，得到其属于哪类单位
   *
   * 根据装甲板标签判断类别，根据滤波器池信息判断是否为新出现的装甲板（是否需要新开滤波器）
   */
  for (const auto & armor_msg : armors->armors)
  {
    geometry_msgs::msg::PoseStamped odom_frame_pose;
    geometry_msgs::msg::PoseStamped camera_frame_pose;
    camera_frame_pose.header.stamp = armors->header.stamp;
    const double time_off = this->get_parameter("timestamp_offset").as_double();
    camera_frame_pose.header = armors->header;
    camera_frame_pose.header.stamp.nanosec += time_off * 1000000;
    camera_frame_pose.pose = armor_msg.pose;
    odom_frame_pose.header.stamp = armors->header.stamp;
    odom_frame_pose.header.frame_id = "odom_frame";

    Eigen::Matrix3d camera2odom_rotation;
    try
    {
      tf2_buffer_->transform(camera_frame_pose, odom_frame_pose, "odom_frame");
      // 构造相机坐标系到惯性坐标系的旋转矩阵
      const geometry_msgs::msg::TransformStamped camera2odom_tranform =
        tf2_buffer_->lookupTransform("odom_frame", "camera_frame", armors->header.stamp);
      const Eigen::Quaterniond camera2odom_quaternion(
        camera2odom_tranform.transform.rotation.w, camera2odom_tranform.transform.rotation.x,
        camera2odom_tranform.transform.rotation.y, camera2odom_tranform.transform.rotation.z);
      camera2odom_rotation = camera2odom_quaternion.toRotationMatrix();
    }
    catch (const tf2::TransformException &ex)
    {
      RCLCPP_WARN(this->get_logger(), "Failure %s\n", ex.what());
    }

    // Debug
    autoaim_sys_interfaces::msg::Armor odom_armor;
    odom_armor.label = armor_msg.label;
    odom_armor.size = armor_msg.size;
    odom_armor.pose = odom_frame_pose.pose;
//    RCLCPP_INFO(this->get_logger(), "is: %f", odom_armor.pose.position.x);
    odom_armors.armors.emplace_back(odom_armor);

    for (auto unit : units_)
    {
      std::ranges::remove_if(
        unit.armors,
        [&now_time_stamp](const Armor & armor)
        {
          return (now_time_stamp - armor.time_stamp).nanoseconds() > 40 * 1000000; //40ms
        });

      if (unit.armors.empty()) unit.target_status = TargetStatus::LOST;
    }

    // 单位丢失
    auto & match_unit = units_[label_2_index.at(armor_msg.label)];
    if (TargetStatus::LOST == match_unit.target_status) {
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
      Armor armor(initial_x, {p_sigma_x, p_sigma_y, p_sigma_z}, {m_sigma_x, m_sigma_theta, m_sigma_phi});
      armor.label = armor_msg.label;
      armor.size = armor_msg.size;
      armor.time_stamp = armors->header.stamp;
//      armor.target_status = TargetStatus::TRACK;

      match_unit.unit_type = armor_msg.label;
      match_unit.target_status = TargetStatus::TRACK;
      match_unit.armors.push_back(armor);
      continue;
    }

    const auto match_armor = std::ranges::find_if(
      match_unit.armors,
      [&armor_msg, &now_time_stamp, this](const Armor & armor)
      {
        const auto dt = (now_time_stamp - armor.time_stamp).to_chrono<std::chrono::milliseconds>();
        const auto predict_state = armor.system_model->f(armor.lkf->getState(), dt);

        const auto dist_x_2 = (predict_state.x() - armor_msg.pose.position.x) * (predict_state.x() - armor_msg.pose.position.x);
        const auto dist_y_2 = (predict_state.y() - armor_msg.pose.position.y) * (predict_state.y() - armor_msg.pose.position.y);
        const auto dist_z_2 = (predict_state.z() - armor_msg.pose.position.z) * (predict_state.z() - armor_msg.pose.position.z);
        const auto dist = std::sqrt(dist_x_2 + dist_y_2 + dist_z_2);
        if (0 > dist) return false;
        const auto v = dist / (dt.count() * 0.001);
//        RCLCPP_INFO(this->get_logger(), "dist: %f", dist);
//        RCLCPP_INFO(this->get_logger(), "dt: %ld", dt.count());
//        RCLCPP_INFO(this->get_logger(), "V: %f", v);
        return 1000000 > v;
      });

    if (match_unit.armors.cend() == match_armor)
    {
      if (match_unit.armors.size() > 1)
      {
        const auto earliest_iter = std::ranges::max_element(
          match_unit.armors,
          [&now_time_stamp](const Armor & armor1, const Armor & armor2)
          {
            const auto t1 = (now_time_stamp - armor1.time_stamp).nanoseconds();
            const auto t2 = (now_time_stamp - armor2.time_stamp).nanoseconds();
            return t1 < t2;
          }
          );
        match_unit.armors.erase(earliest_iter);
      }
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
      Armor armor(initial_x, {p_sigma_x, p_sigma_y, p_sigma_z}, {m_sigma_x, m_sigma_theta, m_sigma_phi});

      armor.label = armor_msg.label;
      armor.size = armor_msg.size;
      armor.time_stamp = armors->header.stamp;
      match_unit.armors.push_back(armor);

      continue;
    }

     // 量测矩阵
    PositionMeasurement positionMeasurement;
    positionMeasurement.x() = odom_frame_pose.pose.position.x;
    positionMeasurement.y() = odom_frame_pose.pose.position.y;
    positionMeasurement.z() = odom_frame_pose.pose.position.z;
    positionMeasurement.rot_camera2odom() = camera2odom_rotation;

    auto dt = (now_time_stamp - match_armor->time_stamp).to_chrono<std::chrono::milliseconds>();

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
    RCLCPP_INFO(this->get_logger(), "lkf cov: \n%s", toString(match_armor->lkf->getCovariance()).c_str());
//    if (std::abs(x_lkf.x() - positionMeasurement.x() > 1000))
//    {
//      match_armor->system_model = odom_frame_pose.pose.position.x / 1000.0;
//    }
  }

  odom_armors.header = armors->header;
  pub_odom_armors_->publish(odom_armors);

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
      unit.armors
      | std::ranges::views::filter([](const Armor & armor)
      {
        return armor.target_status == TargetStatus::TRACK;
      })
      | std::ranges::views::transform([](const Armor & armor)
      {

        autoaim_sys_interfaces::msg::Armor armor_msg;
        armor_msg.label = armor.label;
        armor_msg.size = armor.size;
        auto & target_state = armor_msg.target_state;
        const State & state = armor.lkf->getState();
        target_state.x = state.x();
        target_state.dx = state.dx();
        target_state.y = state.y();
        target_state.dy = state.dy();
        target_state.z = state.z();
        target_state.dz = state.dz();
        return armor_msg;
      });
    for (const auto tracked_armor_msg : tracked_armors_msg)
    {
      unit_msg.armors.emplace_back(tracked_armor_msg);
    }
    units_msg.units.emplace_back(unit_msg);
  }
  pub_odom_units_->publish(units_msg);
}

}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::TrackerNode)
