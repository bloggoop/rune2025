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
  enum class RobotType
  {
    UnKnown = -1,
    Sentry = 0,
    Hero = 1,
    Infantry = 2,
    AirRobot = 3
  };
  static constexpr RobotType ROBOT_TYPE = RobotType::Infantry;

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
  void HandleUploadCMD_10(const rclcpp::Time& receive_stamp, const std::vector<uint8_t>& data);

  using HandleFunction = std::function<void(const rclcpp::Time&, const std::vector<uint8_t>&)>;
  const std::unordered_map<uint8_t, HandleFunction> handle_packet_ = {
    {1U, [this](auto... args){ return HandleUploadCMD_1(args...); }},
    {2U, [this](auto... args){ return HandleUploadCMD_2(args...); }},
    {3U, [this](auto... args){ return HandleUploadCMD_3(args...); }},
    {4U, [this](auto... args){ return HandleUploadCMD_4(args...); }},
    {5U, [this](auto... args){ return HandleUploadCMD_5(args...); }},
    {6U, [this](auto... args){ return HandleUploadCMD_6(args...); }},
    {10U, [this](auto... args){ return HandleUploadCMD_10(args...); }}
  };

  void modifyAutoAimMode(uint8_t autoaim_mode);
  void modifyMyTeamColor(uint8_t my_team_color);
  void modifyParameters(uint8_t AllowToAttackOutpost,uint8_t AllowToAttackEngineer);
  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster_;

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
  AsyncParametersClientModify::SharedPtr simulation_param_client_modify_;

  AsyncParametersClientModify::SharedPtr back_reco_param_client_modify_;
  AsyncParametersClientModify::SharedPtr left_reco_param_client_modify_;
  AsyncParametersClientModify::SharedPtr right_reco_param_client_modify_;
  // Debug
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_dt_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_speed_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr debug_heat_;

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

  constexpr std::string_view trim(std::string_view sv)
  {
    const auto first = sv.find_first_not_of(" \t\n\r");
    if (first == std::string_view::npos) return {};
    const auto last = sv.find_last_not_of(" \t\n\r");
    return sv.substr(first, last - first + 1);
  }

  template <auto V>
  constexpr std::string getEnumValueNameString()
  {
    return std::string(getEnumValueNameStringView<V>());
  }

  template <auto V>
  constexpr std::string_view getEnumValueNameStringView()
  {
    static_assert(std::is_enum_v<decltype(V)>, "Template parameter must be an enum value");
    return extract_enum_name<V>();
  }

  template <auto V>
  constexpr std::string_view extract_enum_name()
  {
    std::string_view pretty_function = __PRETTY_FUNCTION__;
#if defined(__clang__) || defined(__GNUC__)
    constexpr std::string_view prefix = "[with ";
    const size_t prefix_pos = pretty_function.find(prefix);
    if (prefix_pos == std::string_view::npos) return {};
    
    const size_t end_bracket = pretty_function.find(']', prefix_pos);
    if (end_bracket == std::string_view::npos) return {};
    
    std::string_view args_str = pretty_function.substr(
        prefix_pos + prefix.size(),
        end_bracket - (prefix_pos + prefix.size())
    );
        
    size_t start = 0;
    // split args_str by ';'
    while (start < args_str.size())
    {
      size_t semicolon_pos = args_str.find(';', start);
      std::string_view param = trim(args_str.substr(
        start,
        (semicolon_pos == std::string_view::npos) ? args_str.size() - start : semicolon_pos - start
      ));
      
      // 更新start位置
      start = (semicolon_pos == std::string_view::npos) ? args_str.size() : semicolon_pos + 1;
      
      // 分割参数名和值
      size_t equal_pos = param.find('=');
      if (equal_pos == std::string_view::npos) continue;
      
      std::string_view name = trim(param.substr(0, equal_pos));
      std::string_view value = trim(param.substr(equal_pos + 1));
      
      // split name and value
      if (name == "auto V")
      {
        size_t last_colon = value.rfind("::");
        return (last_colon == std::string_view::npos) ? value : value.substr(last_colon + 2);
      }
    }
#elif defined(_MSC_VER)
    constexpr std::string_view prefix = "extract_enum_name<";
    const size_t prefix_pos = pretty_function.find(prefix);
    if (prefix_pos == std::string_view::npos) return {};
    
    const size_t start_pos = prefix_pos + prefix.size();
    const size_t end_pos = pretty_function.find('>', start_pos);
    if (end_pos == std::string_view::npos) return {};
    
    std::string_view value = trim(pretty_function.substr(start_pos, end_pos - start_pos));
    
    size_t last_colon = value.rfind("::");
    return (last_colon == std::string_view::npos) ? value : value.substr(last_colon + 2);
#else
#endif
        
    return {};
  }
};

} // namespace rm


#endif // INFORMATION_PACKAGE__INFORMATION_NODE_HPP_