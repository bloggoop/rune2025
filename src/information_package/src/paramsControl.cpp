#include "information_package/information_node.hpp"

namespace rm
{
void InformationNode::declareParams()
{
  try
  {
    this->declare_parameter<double>("autoaim_expo", 0.0);
    this->declare_parameter<double>("autoaim_gain", 0.0);
    this->declare_parameter<double>("rune_expo", 0.0);
    this->declare_parameter<double>("rune_gain", 0.0);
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
      "autoaim_expo",
      "autoaim_gain",
      "rune_expo",
      "rune_gain"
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
