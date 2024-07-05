#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
std::pair<double, double> FireControlNode::getBigBulletOffset(double dtheta, double distance)
{
  distance = std::clamp(distance, 4.0, 7.0);

  double yaw_offset = 0.0;
  double pitch_offset = 0.0;
  if (std::abs(dtheta) > deg2rad(6.0))
  {
    const int sign = (dtheta < 0) ? -1 : 1;
    const std::vector<double> yaw_offsets = this->get_parameter("big_bullet_yaw_offsets").as_double_array();
    const std::vector<double> pitch_offsets = this->get_parameter("big_bullet_pitch_offsets").as_double_array();
    
    const int index = distance - 4;
    yaw_offset = -sign * yaw_offsets.at(index);
    pitch_offset = -sign * pitch_offsets.at(index);
  }

  return {yaw_offset, pitch_offset};
}
}