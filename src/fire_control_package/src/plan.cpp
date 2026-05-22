#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
void FireControlNode::doPlan(const autoaim_sys_interfaces::msg::TrackedSpinningUnits& spinning_units)
{
    for (int unit_id = 0; unit_id < 8; ++unit_id)
    {
        if (spinning_units.tracked_units.empty()) continue;
        if (!spinning_units.tracked_units.at(unit_id).is_tracked) continue;
        doUnitPlan(spinning_units.tracked_units.at(unit_id), gimbal_traj_points_.at(unit_id), last_gimbal_traj_points_.at(unit_id));
    }
}

void FireControlNode::doUnitPlan(const autoaim_sys_interfaces::msg::TrackedSpinningUnit& spinning_unit, std::vector<GimbalTrajPoint>& traj_points, std::vector<GimbalTrajPoint>& last_traj_points)
{
  SpinResultUnit result;
  const auto trackType = spinning_unit.unit_type;
  result.observe_state = spinning_unit.spinning_state;
  result.observe_stamp = spinning_unit.header.stamp;

  result.now_stamp = this->now();
  const double observe_2_now = (result.now_stamp - result.observe_stamp).seconds();
  result.now_state = updateSpinStatus(result.observe_state, observe_2_now);

  const int horizon = plan_params_.plan_horizon;
  const int half_horizon = horizon / 2;
  const double dt = plan_params_.plan_dt;

  Eigen::Matrix<double, 2, Eigen::Dynamic> ref_traj = Eigen::Matrix<double, 2, Eigen::Dynamic>::Zero(2, horizon);
  Eigen::Matrix<double, 2, Eigen::Dynamic> ref_pitch_traj = Eigen::Matrix<double, 2, Eigen::Dynamic>::Zero(2, horizon);
  Eigen::Matrix<int, 1, Eigen::Dynamic> is_in_fire_ranges = Eigen::Matrix<int, 1, Eigen::Dynamic>::Zero(1, horizon);
  Eigen::Matrix<int, 1, Eigen::Dynamic> armor_ids = Eigen::Matrix<int, 1, Eigen::Dynamic>::Zero(1, horizon);

  const int armor_count = (trackType == "Outpost") ? 3 : 4;

  for (int time_offset_i = -half_horizon + 1; time_offset_i <= half_horizon; ++time_offset_i)
  {
    const double now_2_plan = time_offset_i * dt;
    const auto plan_state = updateSpinStatus(result.now_state, now_2_plan);
    const auto plan_stamp = result.now_stamp + rclcpp::Duration::from_seconds(time_offset_i * dt);

    const auto armor_info = getArmorInfo(plan_stamp, plan_state, 0, armor_count);

    const size_t ref_traj_cnt = time_offset_i + half_horizon - 1;
    ref_traj(0, ref_traj_cnt) = armor_info.aim_yaw;
    ref_traj(1, ref_traj_cnt) = 0.0;
    ref_pitch_traj(0, ref_traj_cnt) = armor_info.aim_pitch;
    ref_pitch_traj(1, ref_traj_cnt) = 0;
    is_in_fire_ranges(0, ref_traj_cnt) = armor_info.is_in_fire_range;
    armor_ids(0, ref_traj_cnt) = armor_info.armor_id;
  }

  const auto& last_traj = last_traj_points;
  if (last_traj.empty()) {
    RCLCPP_INFO(get_logger(), "No last traj, skip history ref");
  }
  else
  {
    if (last_use_plan_stamp_ >= last_traj.front().stamp && last_traj.front().stamp < last_traj.back().stamp)
    {
      for (int i = 0; i < half_horizon; ++i)
      {
        const auto ref_stamp =
          result.now_stamp + rclcpp::Duration::from_seconds((i - half_horizon + 1) * dt);
        if (ref_stamp > last_use_plan_stamp_) {
          continue;
        }
        if (ref_stamp < last_traj.front().stamp || ref_stamp > last_traj.back().stamp) {
          continue;
        }

        const auto right_it = std::lower_bound(
          last_traj.begin(), last_traj.end(), ref_stamp,
          [](const GimbalTrajPoint& point, const rclcpp::Time& time) {
            return point.stamp < time;
          });

        GimbalTrajPoint history_point{};
        if (right_it == last_traj.begin())
        {
          history_point = *right_it;
        }
        else if (right_it == last_traj.end())
        {
          history_point = last_traj.back();
        }
        else
        {
          const auto& right_point = *right_it;
          const auto& left_point = *(right_it - 1);
          const double total_dt = (right_point.stamp - left_point.stamp).seconds();
          if (std::abs(total_dt) < 1e-9)
          {
            history_point = left_point;
          }
          else
          {
            const double ratio = (ref_stamp - left_point.stamp).seconds() / total_dt;
            history_point.origin_yaw =
              left_point.origin_yaw + (right_point.origin_yaw - left_point.origin_yaw) * ratio;
            history_point.yaw_dot =
              left_point.yaw_dot + (right_point.yaw_dot - left_point.yaw_dot) * ratio;
            history_point.origin_pitch =
              left_point.origin_pitch + (right_point.origin_pitch - left_point.origin_pitch) * ratio;
            history_point.pitch_dot =
              left_point.pitch_dot + (right_point.pitch_dot - left_point.pitch_dot) * ratio;
          }
        }

        ref_traj(0, i) = history_point.origin_yaw;
        ref_traj(1, i) = history_point.yaw_dot;
        ref_pitch_traj(0, i) = history_point.origin_pitch;
        ref_pitch_traj(1, i) = history_point.pitch_dot;
      }
    }
  }
  

  auto yaw_results = yaw_planner_->plan(ref_traj);
  auto pitch_results = pitch_planner_->plan(ref_pitch_traj);

  // Export MPC result
  traj_points.clear();
  for (int i = 0; i < horizon - 1; ++i)
  {
    GimbalTrajPoint point{};
    point.stamp = result.now_stamp + rclcpp::Duration::from_seconds((i - half_horizon + 1) * dt);
    point.yaw = yaw_results(0, i);
    point.origin_yaw = ref_traj(0, i);
    point.yaw_dot = yaw_results(1, i);

    point.pitch = pitch_results(0, i);
    point.origin_pitch = ref_pitch_traj(0, i);
    point.pitch_dot = pitch_results(1, i);

    point.yaw_ddot = yaw_results(2, i);
    point.pitch_ddot = pitch_results(2, i);

    const double diff = std::abs(point.origin_yaw - point.yaw);
    
    if (i == 0)
    {
      point.open_fire = (diff < deg2rad(0.2));
    }
    else
    {
      const auto& last_point = traj_points.at(i-1);
      if (last_point.open_fire == 1) {
        point.open_fire = (diff < deg2rad(1.0));
      } else {
        point.open_fire = (diff < deg2rad(0.2));
      }
    }

    if (is_in_fire_ranges(0, i) == 0)
    {
      point.open_fire = 0;
    }

    traj_points.emplace_back(point);
  }
  last_traj_points.clear();
  last_traj_points = traj_points;
}

FireControlNode::SpinResultUnit FireControlNode::computePlanSpinningAim()
{
  // Protect
  if (id_lock_ == -1) return SpinResultUnit();
  if (spinning_target_status_.tracked_units.empty()) return SpinResultUnit();
  if (!spinning_target_status_.tracked_units.at(id_lock_).is_tracked) return SpinResultUnit();

  rclcpp::Time now_stamp = this->now();
  auto gimbal_point = interpolateTrajPoint(now_stamp, id_lock_);
  const auto& traj = gimbal_traj_points_.at(id_lock_);
  const int open_fire_now = sampleTrajOpenFire(traj, now_stamp);
  const auto lead_fire_stamp = now_stamp + rclcpp::Duration::from_seconds(plan_params_.open_fire_cost);
  const auto stop_fire_stamp = now_stamp + rclcpp::Duration::from_seconds(plan_params_.cease_fire_cost);
  if (open_fire_now == 0)
  {
    gimbal_point.open_fire = sampleTrajOpenFire(traj, lead_fire_stamp);
  }
  else
  {
    gimbal_point.open_fire = sampleTrajOpenFire(traj, stop_fire_stamp);
  }
  last_use_plan_stamp_ = now_stamp;

  
  SpinResultUnit result;
  const auto trackType = spinning_target_status_.tracked_units.at(id_lock_).unit_type;
  result.observe_state = spinning_target_status_.tracked_units.at(id_lock_).spinning_state;
  result.observe_stamp = spinning_target_status_.tracked_units.at(id_lock_).header.stamp;

  result.now_stamp = this->now();
  const double observe_2_now = (result.now_stamp - result.observe_stamp).seconds();
  result.now_state = updateSpinStatus(result.observe_state, observe_2_now);

  result.aim_yaw = gimbal_point.yaw;
  result.aim_pitch = gimbal_point.pitch;
  result.aim_yaw_dot = gimbal_point.yaw_dot;
  result.aim_yaw_ddot = gimbal_point.yaw_ddot;
  result.aim_pitch_dot = gimbal_point.pitch_dot;
  result.aim_pitch_ddot = gimbal_point.pitch_ddot;
  result.open_fire_in_plan = gimbal_point.open_fire;

  debug_msg_.origin_yaw = gimbal_point.origin_yaw;
  debug_msg_.plan_yaw = gimbal_point.yaw;
  debug_msg_.plan_yaw_dot = gimbal_point.yaw_dot;
  debug_msg_.plan_yaw_ddot = gimbal_point.yaw_ddot;
  debug_msg_.origin_pitch = gimbal_point.origin_pitch;
  debug_msg_.plan_pitch = gimbal_point.pitch;
  debug_msg_.plan_pitch_dot = gimbal_point.pitch_dot;
  debug_msg_.plan_pitch_ddot = gimbal_point.pitch_ddot;
  debug_msg_.open_fire = gimbal_point.open_fire;

  debug_msg_.plan_yaw_error = gimbal_point.origin_yaw - gimbal_point.yaw;
  debug_msg_.plan_pitch_error = gimbal_point.origin_pitch - gimbal_point.pitch;


  const double yaw_motor_torque = plan_params_.yaw_rotational_inertia * gimbal_point.yaw_ddot;
  const double pitch_motor_torque = plan_params_.pitch_rotational_inertia * gimbal_point.pitch_ddot;

  result.aim_yaw_motor_current = yaw_motor_torque / plan_params_.yaw_motor_torque_constant;
  result.aim_pitch_motor_current = pitch_motor_torque / plan_params_.pitch_motor_torque_constant;

  debug_msg_.plan_yaw_current = result.aim_yaw_motor_current;
  debug_msg_.plan_pitch_current = result.aim_pitch_motor_current;

  result.is_ok = true;
  result.aim_armor_hit_state.dtheta = result.now_state.dtheta; // 暂时适配chooseTrackerModel

  return result;
}

void FireControlNode::updateTargetFromSpinningModel_Plan(FireControlNode::SpinResultUnit& spinning_target,const EulerAngle& now_gimbal, EulerAngle& target_gimbal,  DownloadCMD_1& send_packet, FireControlNode::FireCommand& fire_command)
{
  target_gimbal.yaw = spinning_target.aim_yaw;
  target_gimbal.pitch = spinning_target.aim_pitch;

  target_gimbal.yaw   += deg2rad(shoot_params_.yaw_offset);
  target_gimbal.pitch += deg2rad(shoot_params_.pitch_offset);

  // 装甲板大小 "Small" "Big"
  const std::string aim_armor_size = spinning_target_status_.tracked_units.at(id_lock_).armor_size;

  const double aim_target_horizontal_dist =
        std::sqrt(
          spinning_target.aim_armor_hit_state.center_x * spinning_target.aim_armor_hit_state.center_x +
          spinning_target.aim_armor_hit_state.center_y * spinning_target.aim_armor_hit_state.center_y);

  const EulerAngle gimbal_orientation_range = getAllowableRange(
        aim_target_horizontal_dist,
        (aim_armor_size == "Small") ? ArmorSize::SMALL : ArmorSize::BIG);

  // 下位机做具体限制
  EulerAngle gimbal_orientation_range_slave_limit = gimbal_orientation_range;
  gimbal_orientation_range_slave_limit.pitch = gimbal_orientation_range.pitch *1.3;
  gimbal_orientation_range_slave_limit.yaw   = gimbal_orientation_range.yaw * 1.2;
  send_packet.pitch_allow_range = gimbal_orientation_range_slave_limit.pitch;
  send_packet.yaw_allow_range = gimbal_orientation_range_slave_limit.yaw;

  const auto tracker_stamp = spinning_target_status_.tracked_units.at(id_lock_).header.stamp;
  const double target_valid_time = (this->now() - tracker_stamp).seconds();
  const bool is_target_valid_time_in_range =
        target_valid_time < shoot_params_.target_valid_for_fire_time;

  const bool is_relative_angle_in_range = spinning_target.relativeAngle < deg2rad(55);

  const bool is_bullet_flight_time_in_range =
        spinning_target.bullet_flight_time < shoot_params_.max_bullet_flight_time;
  if (
      is_target_valid_time_in_range &&
      is_bullet_flight_time_in_range&&
      spinning_target.open_fire_in_plan
      )
  {
    fire_command = FireCommand::OPEN_FIRE;
  }

  const auto& dist_s = spinning_target.aim_armor_hit_state;
  const double dist = std::sqrt(
        dist_s.center_x*dist_s.center_x+
        dist_s.center_y*dist_s.center_y+
        dist_s.center_z*dist_s.center_z);
  if (dist < shoot_params_.hight_shoot_dist)
  {
    send_packet.shoot_frequency = static_cast<uint8_t>(shoot_freq_.max);
  }
  else
  {
    send_packet.shoot_frequency = static_cast<uint8_t>(shoot_freq_.mid);
  }
  send_packet.yaw_dot = static_cast<float>(spinning_target.aim_yaw_dot);
  send_packet.yaw_motor_current = static_cast<float>(spinning_target.aim_yaw_motor_current);
  send_packet.pitch_dot = static_cast<float>(spinning_target.aim_pitch_dot);
  send_packet.pitch_motor_current = static_cast<float>(spinning_target.aim_pitch_motor_current);
}


FireControlNode::ArmorInfo FireControlNode::getArmorInfo(const rclcpp::Time& plan_stamp, const autoaim_sys_interfaces::msg::SpinningState& plan_state, int use_skip, size_t armor_count)
{
  double bullet_flight_time = 0;
  {  // 粗预测
    const double now_2_fire = shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
    const auto fire_state = updateSpinStatus(plan_state, now_2_fire);

    const double horizontal_center_dist = std::sqrt(
      fire_state.center_x * fire_state.center_x +
      fire_state.center_y * fire_state.center_y
    );
    if (shoot_params_.is_new_or_old)
    {
      const auto target_p_ = BulletSolveType::Point2D{ horizontal_center_dist, fire_state.z1};
      const auto calcresult_spin = bullet_solve_->calcTheta(target_p_);
      if (not calcresult_spin)
      {
        bullet_solve_->bulletCompensation(
          horizontal_center_dist,
          fire_state.z1,
          0,
          bullet_params.bullet_v,
          bullet_flight_time
        );
      }
      else
      {
        bullet_flight_time = calcresult_spin->bullet_flight_time.count();
      }
    }
    else
    {
      bullet_solve_->bulletCompensation(
        horizontal_center_dist,
        fire_state.z1,
        0,
        bullet_params.bullet_v,
        bullet_flight_time
      );
    }
  }
  std::array<ArmorInfo, 4> armors_info{};
  if (armor_count == 4)
  { // 选择装甲板, 用限制射击角度死限制
    // auto start = std::chrono::high_resolution_clock::now();

    for (size_t armor_id = 0; armor_id <= 3; ++armor_id)
    {
      auto& ainfo = armors_info.at(armor_id);
      ainfo.armor_bullet_flight_time = bullet_flight_time;
      ainfo.aim_pitch = 0;
      ainfo.aim_yaw = 0;
      ainfo.aim_yaw_dot = 0;
      ainfo.armor_id = armor_id;
      Eigen::Vector3d aim_position{}; // 瞄准的虚拟点
      for (int step = 0; step < 2; ++step)
      {
        const double now_2_hit = ainfo.armor_bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
        auto hs = updateSpinStatus(plan_state, now_2_hit);
        
        double r = (armor_id % 2 == 0) ? hs.r1 : hs.r2;
        double z = (armor_id % 2 == 0) ? hs.z1 : hs.z2;
        double theta = std_rad(hs.theta + armor_id * M_PI / 2);

        aim_position.x() = hs.center_x - r * cos(theta);
        aim_position.y() = hs.center_y - r * sin(theta);
        aim_position.z() = z;
        const double horizontal_dist = std::sqrt(aim_position.x()*aim_position.x() + aim_position.y()*aim_position.y());
        if (shoot_params_.is_new_or_old)
        {
          const auto target_p_1 = BulletSolveType::Point2D{ horizontal_dist, aim_position.z() };
          auto calcresult_spin_1 = bullet_solve_ -> calcTheta(target_p_1);
          if(not calcresult_spin_1)
          {
            ainfo.aim_pitch = bullet_solve_->bulletCompensation(
              horizontal_dist, aim_position.z(), hs.center_dz, bullet_params.bullet_v, ainfo.armor_bullet_flight_time);
          }
          else
          {
            ainfo.aim_pitch = calcresult_spin_1->theta;
            ainfo.armor_bullet_flight_time = calcresult_spin_1->bullet_flight_time.count();
          }
        }
        else
        {
          ainfo.aim_pitch = bullet_solve_->bulletCompensation(
            horizontal_dist, aim_position.z(), hs.center_dz, bullet_params.bullet_v, ainfo.armor_bullet_flight_time);
        }
      }
      
      ainfo.hit_state = updateSpinStatus(plan_state, ainfo.armor_bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time);
      ainfo.hit_stamp = plan_stamp + rclcpp::Duration::from_seconds(ainfo.armor_bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time);
      ainfo.aim_position = aim_position;
      
      ainfo.aim_yaw = std::atan2(aim_position.y(), aim_position.x());
      { // calc yaw dot
        double r = (armor_id % 2) ? ainfo.hit_state.r1 : ainfo.hit_state.r2;
        double z = (armor_id % 2) ? ainfo.hit_state.z1 : ainfo.hit_state.z2;
        double theta = std_rad(ainfo.hit_state.theta + armor_id * M_PI / 2);

        double x = aim_position.x();
        double y = aim_position.y();
        double denominator = x * x + y * y;
        if (std::abs(x) > 1e-6 && std::abs(denominator) > 1e-6) 
        {
          ainfo.aim_yaw_dot = 
            x * 
            (
            ( - y / x * (ainfo.hit_state.center_dx + r * std::sin(theta) * ainfo.hit_state.dtheta) )
              + (ainfo.hit_state.center_dy - r * std::cos(theta) * ainfo.hit_state.dtheta)
            ) / 
            denominator;
        } 
        else 
        {
          RCLCPP_WARN(this->get_logger(), "Division by zero detected in solving_speed computation. Setting speed to 0.");
          ainfo.aim_yaw_dot = 0;
        }
      }
    }
  } 
  else if (armor_count == 3)
  {
    for (size_t armor_id = 0; armor_id <= 2; ++armor_id)
    {
      auto& ainfo = armors_info.at(armor_id);
      ainfo.armor_bullet_flight_time = bullet_flight_time;
      ainfo.aim_pitch = 0;
      ainfo.aim_yaw = 0;
      ainfo.aim_yaw_dot = 0;
      ainfo.armor_id = armor_id;
      Eigen::Vector3d aim_position{}; // 瞄准的虚拟点
      for (int step = 0; step < 2; ++step)
      {
        const double now_2_hit = ainfo.armor_bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
        auto hs = updateSpinStatus(plan_state, now_2_hit);
        
        double r = hs.r1;
        double z = [&](){
          if (armor_id == 0) return hs.z1;
          else if (armor_id == 1) return hs.z2;
          else if (armor_id == 2) return hs.z3;
        }();
        double theta = std_rad(hs.theta - armor_id * 2 * M_PI / 3);

        aim_position.x() = hs.center_x - r * cos(theta);
        aim_position.y() = hs.center_y - r * sin(theta);
        aim_position.z() = z;
        const double horizontal_dist = std::sqrt(aim_position.x()*aim_position.x() + aim_position.y()*aim_position.y());
        if (shoot_params_.is_new_or_old)
        {
          const auto target_p_1 = BulletSolveType::Point2D{ horizontal_dist, aim_position.z() };
          auto calcresult_spin_1 = bullet_solve_ -> calcTheta(target_p_1);
          if(not calcresult_spin_1)
          {
            ainfo.aim_pitch = bullet_solve_->bulletCompensation(
              horizontal_dist, aim_position.z(), hs.center_dz, bullet_params.bullet_v, ainfo.armor_bullet_flight_time);
          }
          else
          {
            ainfo.aim_pitch = calcresult_spin_1->theta;
            ainfo.armor_bullet_flight_time = calcresult_spin_1->bullet_flight_time.count();
          }
        }
        else
        {
          ainfo.aim_pitch = bullet_solve_->bulletCompensation(
            horizontal_dist, aim_position.z(), hs.center_dz, bullet_params.bullet_v, ainfo.armor_bullet_flight_time);
        }
      }
      
      ainfo.hit_state = updateSpinStatus(plan_state, ainfo.armor_bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time);
      ainfo.hit_stamp = plan_stamp + rclcpp::Duration::from_seconds(ainfo.armor_bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time);
      ainfo.aim_position = aim_position;
      
      ainfo.aim_yaw = std::atan2(aim_position.y(), aim_position.x());
      { // calc yaw dot
        double r = ainfo.hit_state.r1;
        double z = [&](){
          if (armor_id == 0) return ainfo.hit_state.z1;
          else if (armor_id == 1) return ainfo.hit_state.z2;
          else if (armor_id == 2) return ainfo.hit_state.z3;
        }();
        double theta = std_rad(ainfo.hit_state.theta - armor_id * 2 * M_PI / 3);

        double x = aim_position.x();
        double y = aim_position.y();
        double denominator = x * x + y * y;
        if (std::abs(x) > 1e-6 && std::abs(denominator) > 1e-6) 
        {
          ainfo.aim_yaw_dot = 
            x * 
            (
            ( - y / x * (ainfo.hit_state.center_dx + r * std::sin(theta) * ainfo.hit_state.dtheta) )
              + (ainfo.hit_state.center_dy - r * std::cos(theta) * ainfo.hit_state.dtheta)
            ) / 
            denominator;
        } 
        else 
        {
          RCLCPP_WARN(this->get_logger(), "Division by zero detected in solving_speed computation. Setting speed to 0.");
          ainfo.aim_yaw_dot = 0;
        }
      }
    }
  }


    // auto end = std::chrono::high_resolution_clock::now();
    // auto cost = std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count() * 1e-6;

    // RCLCPP_INFO(get_logger(), "for data cost: %lf ms", cost);
    // list armors_info for debug
    // for (size_t armor_id = 0; armor_id <= 3; ++armor_id)
    // {
    //   const auto& ainfo = armors_info.at(armor_id);
    // }

    // select armor
    int select_armor_id = -1;
    double min_diff_angle = std::numeric_limits<double>::infinity();

    // RCLCPP_INFO(this->get_logger(), "time_offset_i: %d, center_aim_yaw: %lf", time_offset_i, center_aim_yaw);
    for (size_t armor_id = 0; armor_id <= armor_count - 1; ++armor_id)
    {
      if (armor_count == 4)
      {
        if (use_skip == 1)
        {
          if (armor_id == 1 || armor_id == 3) continue;
        }
        if (use_skip == 2)
        {
          if (armor_id != 0) continue;
        }
      }
      else if (armor_id == 3)
      {
        if (use_skip == 2)
        {
          if (armor_id != 0) continue;
        }
      }

      const auto& ainfo = armors_info.at(armor_id);
      const double center_aim_yaw = std::atan2(ainfo.hit_state.center_y, ainfo.hit_state.center_x);

      double armor_angle = (armor_count == 4)? 
        std_rad(armors_info.at(armor_id).hit_state.theta + armor_id * M_PI / 2) :
        std_rad(armors_info.at(armor_id).hit_state.theta - armor_id * 2 * M_PI / 3);
      double diff_angle =  std_rad((M_PI - (armor_angle - center_aim_yaw))-M_PI);

      // RCLCPP_INFO(this->get_logger(), "time_offset_i: %d, armor_id: %lu, diff_angle: %lf", time_offset_i, armor_id, rad2deg(diff_angle));

      if (min_diff_angle > std::abs(diff_angle))
      {
        min_diff_angle = std::abs(diff_angle);
        select_armor_id = armor_id;
      }
    }

    if (select_armor_id == -1)
    {
      RCLCPP_WARN(get_logger(), "Fuck");
    }

    auto& select_ainfo = armors_info.at(select_armor_id);
    if (min_diff_angle < deg2rad(45))
    {
      select_ainfo.is_in_fire_range = 1;
    }
    return select_ainfo;
}
} // namespace rm