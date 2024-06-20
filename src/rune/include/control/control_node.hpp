#ifndef RUNE_CONTROL_NODE_HPP_
#define RUNE_CONTROL_NODE_HPP_

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Eigen>
#include <cstdint>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <std_msgs/msg/float64.hpp>
#include "drivers_interfaces/msg/serial_data.hpp"
#include "rune_sys_interfaces/msg/target.hpp"

#include <Eigen/Eigen>
#include <algorithm>
#include <string>

#include "bullet_solve.hpp"
#include "protocol.hpp"

namespace rune
{

class ControlNode : public rclcpp::Node
{
  struct EulerAngle
  {
    double roll;
    double pitch;
    double yaw;
  };

  enum class RuneStatue {
    NONE,  /**< 空*/
    SMALL, /**< 小符模式*/
    BIG    /**< 大符模式*/
  };

  enum class LightColor {
    RED  = 1, /**< 红色*/
    BLUE = 2  /**< 蓝色*/
  };

public:
  ControlNode(const rclcpp::NodeOptions & options);
  ~ControlNode();

  void targetCallback(const rune_sys_interfaces::msg::Target::ConstSharedPtr & target_msg);

private:
  double buttle_speed_;       /**< 弹速(m/s) */
  int shoot_frequency_;       /**< 射频 */
  double yaw_compensation_;   /**< yaw补偿(°) */
  double pitch_compensation_; /**< pitch补偿(°) */
  double keep_track_time_;    /**< 跟踪时间(s) */

  const std::string sub_target_topic_name_      = "/rune/target";
  const std::string send_serial_topic_name_     = "/driver/serial/send";
  const std::string pub_debug_yaw_topic_name_   = "/rune/debug/yaw";
  const std::string pub_debug_pitch_topic_name_ = "/rune/debug/pitch";
  const std::string pub_debug_odom_target_name_ = "/rune/debug/odom_pose";

  rune_sys_interfaces::msg::Target target_state_;

  rclcpp::TimerBase::SharedPtr gimbal_timer_;
  rclcpp::TimerBase::SharedPtr params_timer_;
  std::shared_ptr<BulletSolve> bullet_solve_ = std::make_shared<BulletSolve>();

  rclcpp::Publisher<drivers_interfaces::msg::SerialData>::SharedPtr send_serial_data_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_yaw_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_pitch_;
  rclcpp::Publisher<rune_sys_interfaces::msg::Target>::SharedPtr pub_debug_odom_target_;

  rclcpp::Subscription<rune_sys_interfaces::msg::Target>::SharedPtr sub_target_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};

  /**
   * @brief Shooting evaluation is used to determine whether a shot can be fired
   * 
   * @param target_eulerangle target Euler Angle
   * @return true 
   * @return false 
   */
  bool isAllowShoot(const EulerAngle & target_eulerangle);

  /**
   * @brief Whether it is safe is judged according to the target Euler Angle to avoid head shaking
   * 
   * @param target_eulerangle target Euler Angle
   * @return true 
   * @return false 
   */
  bool isSafe(const EulerAngle & target_eulerangle);

  /**
   * @brief The quaternion to the Euler Angle
   * 
   * @param q quaternion
   * @return EulerAngle Euler Angle
   */
  EulerAngle Quaterniond2EulerAngle(const Eigen::Quaterniond & q);

  /**
   * @brief Get the current Euler Angle of the Gimbal
   * 
   * @return EulerAngle 
   */
  EulerAngle getGimbalEulerAngle();

  /**
   * @brief Control gimbal
   */
  void controlGimbal();

  /**
   * @brief update target state
   */
  void updateState();

  /**
   * @brief update param-server
   */
  void updateParams();

  constexpr inline double rad2deg(double rad) { return rad / M_PI * 180.0; }
  constexpr inline double deg2rad(double deg) { return deg / 180.0 * M_PI; }
};

}  // namespace rune

#endif  // RUNE_CONTROL_NODE_HPP_