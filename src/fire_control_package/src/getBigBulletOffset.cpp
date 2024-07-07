#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
std::pair<double, double> FireControlNode::getBigBulletOffset(double dtheta, double distance)
{
  int distance_seg = static_cast<int>(std::clamp(distance, 4.0, 7.0));

  double yaw_offset = 0.0;
  double pitch_offset = 0.0;
  if (std::abs(dtheta) > deg2rad(6.0))
  {
    const int sign = (dtheta < 0) ? -1 : 1;
    const std::vector<double> yaw_offsets = this->get_parameter("big_bullet_yaw_offsets").as_double_array();
    const std::vector<double> pitch_offsets = this->get_parameter("big_bullet_pitch_offsets").as_double_array();
    
    const int index = distance_seg - 4;
    if(distance<4)
    {
      yaw_offset = -sign*yaw_offsets.at(0)/4*distance;
    }
    else if(distance<5)
    {
      yaw_offset = -sign*(yaw_offsets.at(1)-yaw_offsets.at(0))*(distance-distance_seg);
    }
    else if(distance<6)
    {
      yaw_offset = -sign*(yaw_offsets.at(2)-yaw_offsets.at(1))*(distance-distance_seg);
    }
    else if(distance<7)
    {
      yaw_offset = -sign*(yaw_offsets.at(3)-yaw_offsets.at(2))*(distance-distance_seg);
    }
    else
    {
      yaw_offset = -sign*yaw_offsets.at(3);
    }
  }

  return {yaw_offset, pitch_offset};
}
}