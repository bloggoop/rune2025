#include "information_package/information_node.hpp"

namespace rm
{
void InformationNode::declareParams()
{
  try
  {
    this->declare_parameter<double>("gimbal2camera/translation/x", 0.0);
    this->declare_parameter<double>("gimbal2camera/translation/y", 0.0);
    this->declare_parameter<double>("gimbal2camera/translation/z", 0.0);
    this->declare_parameter<double>("gimbal2camera/rotation/x", 0.0);
    this->declare_parameter<double>("gimbal2camera/rotation/y", 0.0);
    this->declare_parameter<double>("gimbal2camera/rotation/z", 0.0);
    this->declare_parameter<double>("gimbal2camera/rotation/w", 0.0);

    this->declare_parameter<double>("gimbal2VT/translation/x", 0.0);
    this->declare_parameter<double>("gimbal2VT/translation/y", 0.0);
    this->declare_parameter<double>("gimbal2VT/translation/z", 0.0);
    this->declare_parameter<double>("gimbal2VT/rotation/x", 0.0);
    this->declare_parameter<double>("gimbal2VT/rotation/y", 0.0);
    this->declare_parameter<double>("gimbal2VT/rotation/z", 0.0);
    this->declare_parameter<double>("gimbal2VT/rotation/w", 0.0);

    autoaim_expo_ = this->declare_parameter<double>("autoaim_expo", 0.0);
    autoaim_gain_ = this->declare_parameter<double>("autoaim_gain", 0.0);
    rune_hometest_expo_ = this->declare_parameter<double>("rune_hometest_expo", 0.0);
    rune_hometest_gain_ = this->declare_parameter<double>("rune_hometest_gain", 0.0);
    rune_competition_expo_ = this->declare_parameter<double>("rune_competition_expo", 0.0);
    rune_competition_gain_ = this->declare_parameter<double>("rune_competition_gain", 0.0);
  }
  catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void InformationNode::checkParams()
{
  try
  {
    // clang-format off
    std::vector<rclcpp::Parameter> show_params = this->get_parameters({
      "gimbal2camera/translation/x",
      "gimbal2camera/translation/y",
      "gimbal2camera/translation/z",
      "gimbal2camera/rotation/x",
      "gimbal2camera/rotation/y",
      "gimbal2camera/rotation/z",
      "gimbal2camera/rotation/w",
      "gimbal2VT/translation/x",
      "gimbal2VT/translation/y",
      "gimbal2VT/translation/z",
      "gimbal2VT/rotation/x",
      "gimbal2VT/rotation/y",
      "gimbal2VT/rotation/z",
      "gimbal2VT/rotation/w",
      "autoaim_expo",
      "autoaim_gain",
      "rune_hometest_expo",
      "rune_hometest_gain",
      "rune_competition_expo",
      "rune_competition_gain"
       });
    // clang-format on
    for (const auto & param : show_params)
    {
      if ("double" == param.get_type_name())
      {
        RCLCPP_INFO(this->get_logger(), "%s = %f", param.get_name().c_str(), param.as_double());
      }
      else if ("bool" == param.get_type_name())
      {
        RCLCPP_INFO(this->get_logger(), "%s = %d", param.get_name().c_str(), param.as_bool());
      }
      else if ("string" == param.get_type_name())
      {
        RCLCPP_INFO(this->get_logger(), "%s = %s", param.get_name().c_str(), param.as_string().c_str());
      }
    }
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Load Params error: %s", e.what());
  }
}
}  // namespace rm
