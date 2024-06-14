#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
int FireControlNode::getLockIdForHero
(int last_lock_id, const rclcpp::Time& now_stamp, const rm_msg::TrackedUnits& ls, const rm_msg::TrackedSpinningUnits& ss)
{
  return getLockIdForInfantry(last_lock_id, now_stamp, ls, ss);
}
}