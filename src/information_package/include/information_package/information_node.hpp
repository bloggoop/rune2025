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
#include <bitset>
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
#include "autoaim_sys_interfaces/msg/invincible_state.hpp"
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

namespace rm
{
class InformationNode : public rclcpp::Node
{
  class AsyncParametersClientModify : public rclcpp::AsyncParametersClient
  {
  using ResultFutureSharedPtr = std::shared_future<rcl_interfaces::msg::SetParametersResult>;
  private:
    ResultFutureSharedPtr result_future_;
    std::vector<rclcpp::Parameter> params_;
    std::vector<rclcpp::Parameter> last_modify_;
    rclcpp::Node* node_;
    std::string node_name_;
  public:
    RCLCPP_SMART_PTR_DEFINITIONS(AsyncParametersClientModify)

    AsyncParametersClientModify(rclcpp::Node* node, const std::string& node_name)
      : rclcpp::AsyncParametersClient(node, node_name), node_(node), node_name_(node_name) {}

    void set_parameters(const std::vector<rclcpp::Parameter>& params)
    {
      using namespace std::chrono_literals;
      if (!this->service_is_ready())
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,"%s service not available, skipping parameter set.", node_name_.c_str());
        return;
      }

      auto modify_view = params
      | std::ranges::views::filter(
        [this](const rclcpp::Parameter& param)
        {
          auto last_param = std::find_if(this->params_.begin(), this->params_.end(),
            [param](const rclcpp::Parameter& p)
            {
              return p.get_name() == param.get_name();
            });
          
          if (last_param == this->params_.end())
          {
            return true;
          }
          
          if (*last_param != param)
          {
            return true;
          }

          return false;
        });

      if (modify_view.empty()) return;

      const std::vector<rclcpp::Parameter> modify(modify_view.begin(), modify_view.end());

      const auto result_callback =
      [this, modify](const ResultFutureSharedPtr& future_result)
      {
        const auto result = future_result.get();
        if (!result.successful)
        {
          RCLCPP_ERROR(node_->get_logger(), "Failed to set parameter: %s", result.reason.c_str());
          return;
        }
        
        std::stringstream ss;
        ss << "\nSuccessfully set parameters:";
        ss << "\n    Node name: " << node_name_.c_str();
        for (const auto& param : modify)
        {
          ss << "\n        Parameter name: " << param.get_name();
          ss << "\n            Parameter value (" << param.get_type_name() << "): " << param.value_to_string();
        }
        RCLCPP_INFO(node_->get_logger(), "%s", ss.str().c_str());
      };

      if (!result_future_.valid())
      {
        result_future_ = this->set_parameters_atomically(modify, result_callback);
        last_modify_ = modify;
        return;
      }

      if (result_future_.wait_for(0s) == std::future_status::ready)
      {
        if (result_future_.get().successful)
        {
          for (const auto& param : last_modify_)
          {
            auto match_param = std::find_if(this->params_.begin(), this->params_.end(),
              [param](rclcpp::Parameter& p)
              {
                return p.get_name() == param.get_name();
              });
            if (match_param == this->params_.end())
            {
              this->params_.emplace_back(param);
              continue;
            }
            *match_param = param;
          }
        }

        if (modify != last_modify_)
        {
          result_future_ = this->set_parameters_atomically(modify, result_callback);
          last_modify_ = modify;
        }
      }

    }
  };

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
  rclcpp::Publisher<autoaim_sys_interfaces::msg::InvincibleState>::SharedPtr pub_invincible_state_;

  void receiveCallback(const drivers_interfaces::msg::SerialData::ConstSharedPtr & serial_data);

  void HandleUploadCMD_1(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);
  void HandleUploadCMD_2(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);
  void HandleUploadCMD_3(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);
  void HandleUploadCMD_4(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);
  void HandleUploadCMD_5(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);
  void HandleUploadCMD_6(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);

  using HandleFunction = std::function<void(const rclcpp::Time&, const std::vector<uint8_t>&)>;
  const std::unordered_map<uint8_t, HandleFunction> handle_packet_ = {
    {1U, std::bind(&InformationNode::HandleUploadCMD_1, this, std::placeholders::_1, std::placeholders::_2)},
    {2U, std::bind(&InformationNode::HandleUploadCMD_2, this, std::placeholders::_1, std::placeholders::_2)},
    {3U, std::bind(&InformationNode::HandleUploadCMD_3, this, std::placeholders::_1, std::placeholders::_2)},
    {4U, std::bind(&InformationNode::HandleUploadCMD_4, this, std::placeholders::_1, std::placeholders::_2)},
    {5U, std::bind(&InformationNode::HandleUploadCMD_5, this, std::placeholders::_1, std::placeholders::_2)},
    {6U, std::bind(&InformationNode::HandleUploadCMD_6, this, std::placeholders::_1, std::placeholders::_2)}};

  void modifyAutoAimMode(uint8_t autoaim_mode);
  void modifyMyTeamColor(uint8_t my_team_color);
  void modifyParameters(uint8_t AllowToAttackOutpost,uint8_t AllowToAttackEngineer);
  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf2_static_broadcaster_;

  // Params
  std::unordered_map<uint8_t, std::string> autoaim_mode_map_ = {
    {0x00,  "normal"},
    {0x01, "autoaim"},
    {0x02,   "small"},
    {0x03,     "big"}
  };
  AsyncParametersClientModify::SharedPtr reco_param_client_modify_;
  AsyncParametersClientModify::SharedPtr rune_openvino_param_client_modify_;
  AsyncParametersClientModify::SharedPtr fc_param_client_modify_;
  AsyncParametersClientModify::SharedPtr rune_pre_param_client_modify_;
  AsyncParametersClientModify::SharedPtr camera_param_client_modify_;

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