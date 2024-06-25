#ifndef INFORMATION_PACKAGE__INFORMATION_NODE_HPP_
#define INFORMATION_PACKAGE__INFORMATION_NODE_HPP_

// ROS2 .h

// clang-format off
// C++
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <unordered_map>
#include <algorithm>
#include <ranges>
#include <cmath>
// clang-format on

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <rclcpp/parameter.hpp>

#include "autoaim_sys_interfaces/msg/serial_data.hpp"
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "drivers_interfaces/msg/serial_data.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// TF2
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>

// Protocol
#include "information_package/protocol.hpp"

#define RuneCompetitionMode 0

namespace rm
{
class InformationNode : public rclcpp::Node
{
  enum TeamColor : uint8_t
  {
    NONE_TEAM = 0x00,
    RED_TEAM = 0x1F,
    BLUE_TEAM = 0xF1
  };
private:
  rclcpp::CallbackGroup::SharedPtr receive_serial_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::Subscription<drivers_interfaces::msg::SerialData>::SharedPtr receive_serial_data_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;

  void receiveCallback(const drivers_interfaces::msg::SerialData::ConstSharedPtr & serial_data);

  void HandleUploadCMD_1(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);
  void HandleUploadCMD_2([[maybe_unused]]const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);
  void HandleUploadCMD_3(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);
  using HandleFunction = std::function<void(const rclcpp::Time&, const std::vector<uint8_t>&)>;
  const std::unordered_map<uint8_t, HandleFunction> handle_packet_ = {
    {1U, std::bind(&InformationNode::HandleUploadCMD_1, this, std::placeholders::_1, std::placeholders::_2)},
    {2U, std::bind(&InformationNode::HandleUploadCMD_2, this, std::placeholders::_1, std::placeholders::_2)},
    {3U, std::bind(&InformationNode::HandleUploadCMD_3, this, std::placeholders::_1, std::placeholders::_2)}};


  void setRecoColorAsync(const rclcpp::Parameter & param);
  void setRuneRecoColorAsync(const rclcpp::Parameter & param);
  void setRecoStatusAsync(const rclcpp::Parameter & param);
  void setRuneRecoStatusAsync(const rclcpp::Parameter & param);
  void setFCParamAsync(const rclcpp::Parameter & param);
  void setRuneFCParamAsync(const rclcpp::Parameter & param);
  void setCameraExpoParamAsync(const rclcpp::Parameter & param);
  void setCameraGainParamAsync(const rclcpp::Parameter & param);
  void setFCOutpostParamAsync(const rclcpp::Parameter & param);
  void setFCSentryParamAsync(const rclcpp::Parameter & param);

  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf2_static_broadcaster_;

  // Params
  double autoaim_expo_ = 0.0;
  double autoaim_gain_ = 0.0;
  double rune_hometest_expo_ = 0.0;
  double rune_hometest_gain_ = 0.0;
  double rune_competition_expo_ = 0.0;
  double rune_competition_gain_ = 0.0;
  std::unordered_map<uint8_t, std::string> autoaim_mode_map_ = {
    {0x00,  "normal"},
    {0x01, "autoaim"},
    {0x02,   "small"},
    {0x03,     "big"}
  };
  using ResultFuturePtr = std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>;
  bool initial_set_param_ = false;
  uint8_t previous_my_team_color_ = NONE_TEAM;
  rclcpp::AsyncParametersClient::SharedPtr reco_param_client_;
  rclcpp::AsyncParametersClient::SharedPtr rune_reco_param_client_;
  ResultFuturePtr set_reco_color_future_;
  ResultFuturePtr set_rune_reco_color_future_;

  rclcpp::AsyncParametersClient::SharedPtr camera_param_client_;
  ResultFuturePtr set_camera_expo_param_future_;
  ResultFuturePtr set_camera_gain_param_future_;

  int reco_status_last = 1;
  ResultFuturePtr set_reco_status_future_;
  ResultFuturePtr set_rune_reco_status_future_;

  rclcpp::AsyncParametersClient::SharedPtr fc_param_client_;
  rclcpp::AsyncParametersClient::SharedPtr rune_fc_param_client_;
  ResultFuturePtr set_fc_param_future_;
  ResultFuturePtr set_rune_fc_param_future_;
  std::string autoaim_status_last;

  ResultFuturePtr set_fc_param_future_outpost_;
  bool allow_attack_outpost_last = false;

  ResultFuturePtr set_fc_param_future_sentry_;
  bool sentry_invincible_last = true;

  // Debug
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_dt_;

public:
  explicit InformationNode(const rclcpp::NodeOptions& options);
  ~InformationNode() = default;

  /**
   * @brief 从ROS2参数服务器定义参数
   */
  void declareParams();
  /**
   * @brief 从ROS2参数服务器检查参数
   */
  void checkParams();
};

} // namespace rm


#endif // INFORMATION_PACKAGE__INFORMATION_NODE_HPP_