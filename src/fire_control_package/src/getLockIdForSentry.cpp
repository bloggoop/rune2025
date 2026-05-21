#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
int FireControlNode::getLockIdForSentry
(int last_lock_id, const rclcpp::Time& now_stamp, const rm_msg::TrackedUnits& ls, const rm_msg::TrackedSpinningUnits& ss)
{
  int now_lock_id = -1;
  // 如果锁定过时，取消锁定
  if ((now_stamp - id_lock_stamp_).seconds() > shoot_params_.keep_look_time)
  {
    now_lock_id = -1;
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

  /*
  // 如果英雄已经被追踪了，优先锁定英雄
  if (ls.tracked_units.at(label_2_index.at("One")).is_tracked ||
      ss.tracked_units.at(label_2_index.at("One")).is_tracked)
  {
    now_lock_id = label_2_index.at("One");
    updateIdLockStamp();
    return now_lock_id;
  }
  */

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
  { // 寻找可以锁定的敌方
    double min_dist = std::numeric_limits<double>::infinity();
    int min_index = -1;
    for (int unit_id = 0; unit_id < 8; unit_id++)
    {
      // 是否允许打前哨站
      if (unit_id == label_2_index.at("Outpost"))
      {
        if (!allow_attack_outpost_) continue;
      } 
      // 是否允许打无敌哨兵
      if (unit_id == label_2_index.at("Sentry"))
      {
        if(is_invincible[5]) continue;
      }
      // 是否允许打工程
     if(unit_id == label_2_index.at("Two"))
      {
        if(!allow_attack_engineer_) continue;
      }
      
      const auto & lsUnit = ls.tracked_units.at(unit_id);
      const auto & ssUnit = ss.tracked_units.at(unit_id);

      // 信任线性模型收敛的距离
      const auto& target_state = lsUnit.tracked_armor.target_state;
      const auto& target_dist = std::sqrt(
        target_state.x*target_state.x+
        target_state.y*target_state.y+
        target_state.z*target_state.z);
      // 距离过远弹道差
      if (target_dist > shoot_params_.max_tracker_dist)
      {
        continue;
      }

      if (lsUnit.is_tracked)
      {
        const auto& s = lsUnit.tracked_armor.target_state;
        const double dist = std::sqrt(s.x*s.x + s.y*s.y + s.z*s.z);
        if (dist < min_dist)
        {
          min_dist = dist;
          min_index = unit_id;
        }
      }
      if (ssUnit.is_tracked)
      {
        const auto& s = ssUnit.spinning_state;
        const double dist = std::sqrt(s.center_x*s.center_x + s.center_y*s.center_y + s.center_z*s.center_z);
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