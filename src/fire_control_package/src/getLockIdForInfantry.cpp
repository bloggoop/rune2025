#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
int FireControlNode::getLockIdForInfantry
(int last_lock_id, const rclcpp::Time& now_stamp, const rm_msg::TrackedUnits& ls, const rm_msg::TrackedSpinningUnits& ss)
{
  int now_lock_id = -1;
  // 如果锁定过时，取消锁定
  if ((now_stamp - id_lock_stamp_).seconds() > shoot_params_.keep_look_time)
  {
    now_lock_id = -1;
  }

  // 如果操作手右键松开，则清空锁定
  autoaim_mode_ = this->get_parameter("autoaim_mode").as_string();
  if(autoaim_mode_ == "normal")
  {
    return -1;
  }

  // Update id_lock stamp
  const auto updateIdLockStamp =
  [&, this]()
  {
    // Protect id range
    if (now_lock_id < 0 || now_lock_id > 7)
    {
      RCLCPP_ERROR(this->get_logger(), "updateIdLockStamp: ID Lock Out of Range.");
      now_lock_id = -1;
      return;
    }
    if (
      ls.tracked_units.at(now_lock_id).is_tracked &&
      id_lock_stamp_ < ls.tracked_units.at(now_lock_id).header.stamp)
    {
      id_lock_stamp_ = ls.tracked_units.at(now_lock_id).header.stamp;
    }

    if (
      ss.tracked_units.at(now_lock_id).is_tracked &&
      id_lock_stamp_ < ss.tracked_units.at(now_lock_id).header.stamp)
    {
      id_lock_stamp_ = ss.tracked_units.at(now_lock_id).header.stamp;
    }
  };

  // 如果英雄已经被追踪了，优先锁定英雄
  if (ls.tracked_units.at(label_2_index.at("One")).is_tracked ||
      ss.tracked_units.at(label_2_index.at("One")).is_tracked)
  {
    now_lock_id = label_2_index.at("One");
    updateIdLockStamp();
    return now_lock_id;
  }

  // 如果已经锁定了敌方
  if (last_lock_id != -1)
  { // 则更新锁定的time stamp
    if (0 > last_lock_id || last_lock_id > 7)
    {
      RCLCPP_ERROR(this->get_logger(), "last_lock_id Out of Range.");
      return -1;
    }
    now_lock_id = last_lock_id;
    updateIdLockStamp();
  }
  else // 如果没有锁定敌方
  { 
    // 寻找可以锁定的敌方
    /*
      对于步兵来说，操作手的意愿为最高优先级，故使用最靠近图传中心的目标
    */
    const auto odom2VT =
      [this](const std::array<double, 3>& odom_p, const rclcpp::Time& stamp)->std::array<double, 3>
      {
        geometry_msgs::msg::PoseStamped odom_frame_pose;
        odom_frame_pose.header.frame_id = "odom_frame"; 
        odom_frame_pose.pose.position.x = odom_p.at(0);
        odom_frame_pose.pose.position.y = odom_p.at(1);
        odom_frame_pose.pose.position.z = odom_p.at(2);
        odom_frame_pose.header.stamp = stamp;

        geometry_msgs::msg::PoseStamped VT_frame_pose;
        VT_frame_pose.header.frame_id = "VT_frame";
        VT_frame_pose.header.stamp = stamp;
        try
        {
          tf2_buffer_->transform(odom_frame_pose, VT_frame_pose, "VT_frame");
        }
        catch (const tf2::TransformException & ex)
        {
          RCLCPP_WARN(this->get_logger(), "Failure: %s.", ex.what());
        }
        catch (...)
        {
          RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
        }
        const auto& p = VT_frame_pose.pose.position;
        return {p.x, p.y, p.z};
      };


    double min_dist = std::numeric_limits<double>::infinity();
    int min_index = -1;
    for (int unit_id = 0; unit_id < 8; unit_id++)
    {
      const auto & lsUnit = ls.tracked_units.at(unit_id);
      const auto & ssUnit = ss.tracked_units.at(unit_id);

      // 信任线性模型收敛的距离
      const auto& target_state = lsUnit.tracked_armor.target_state;
      const auto [VT_px, VT_py, VT_pz] = odom2VT({target_state.x, target_state.y, target_state.z}, lsUnit.header.stamp);
      const auto& target_dist = std::sqrt(
        VT_py*VT_py + VT_pz*VT_pz);

      if (lsUnit.is_tracked)
      {
        const auto& s = lsUnit.tracked_armor.target_state;
        const auto [VT_px, VT_py, VT_pz] = odom2VT({s.x, s.y, s.z}, lsUnit.header.stamp);
        const double dist = std::sqrt(VT_py*VT_py + VT_pz*VT_pz);
        if (dist < min_dist)
        {
          min_dist = dist;
          min_index = unit_id;
        }
      }
      if (ssUnit.is_tracked)
      {
        const auto& s = ssUnit.spinning_state;
        const auto [VT_px, VT_py, VT_pz] = odom2VT({s.center_x, s.center_y, s.center_z}, lsUnit.header.stamp);
        const double dist = std::sqrt(VT_py*VT_py + VT_pz*VT_pz);
        if (dist < min_dist)
        {
          min_dist = dist;
          min_index = unit_id;
        }
      }
    }
    if (min_index == -1) return -1;
    now_lock_id = min_index;
    updateIdLockStamp();
  }

  return now_lock_id;
}
}