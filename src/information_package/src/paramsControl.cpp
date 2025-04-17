#include "information_package/information_node.hpp"

namespace rm
{
void InformationNode::declareParams()
{
  try
  {
    using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
    using P = rclcpp::ParameterValue;
    const ParamsMap params{
      {"autoaim_expo", P(0.0)},
      {"autoaim_gain", P(0.0)},
      {"rune_expo",    P(0.0)},
      {"rune_gain",    P(0.0)}
    };
    declare_parameters("", params);
  }
  catch (const std::runtime_error& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
  }
}

void InformationNode::checkParams()
{
  try
  {
    const auto params_name = list_parameters({}, 1).names;
    if (params_name.empty())
    {
      RCLCPP_ERROR(get_logger(), "No Parameters Loaded.");
      exit(101);
    }

    const auto show_params = get_parameters(params_name);

    for (const auto& param : show_params)
    {
      RCLCPP_INFO(get_logger(), "%s = %s", param.get_name().c_str(), param.value_to_string().c_str());
    }
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException & e)
  {
    RCLCPP_ERROR(get_logger(), "Load Params error: %s", e.what());
  }
}
}  // namespace rm
