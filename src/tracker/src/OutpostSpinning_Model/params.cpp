#include "tracker/OutpostSpinning_Model/OutpostSpinning_Model.hpp"

namespace rm::tracker
{
  void OutpostSpinning_Model::declareParams()
  {
    try
    {
      debug_ = this->declare_parameter<bool>("debug", false);
      this->declare_parameter<double>("outpost_model_process_sigma_x", 0.0);
      this->declare_parameter<double>("outpost_model_process_sigma_y", 0.0);
      this->declare_parameter<double>("outpost_model_process_sigma_theta", 0.0);
      this->declare_parameter<double>("outpost_model_measure_sigma_x", 0.0);
      this->declare_parameter<double>("outpost_model_measure_sigma_alpha", 0.0);
      this->declare_parameter<double>("outpost_model_measure_sigma_beta", 0.0);
      this->declare_parameter<double>("outpost_model_measure_sigma_theta", 0.0);
    }
    catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException& e)
    {
      RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
    }
  }
  void OutpostSpinning_Model::paramsUpdater()
  {
    debug_       =this->get_parameter("debug").as_bool();
  }
  void OutpostSpinning_Model::checkParams()
  {
    try
    {
      std::vector<rclcpp::Parameter> show_params = this->get_parameters(
      {"debug",
      "outpost_model_process_sigma_x",
      "outpost_model_process_sigma_y",
      "outpost_model_process_sigma_theta",
      "outpost_model_measure_sigma_x",
      "outpost_model_measure_sigma_alpha",
      "outpost_model_measure_sigma_beta",
      "outpost_model_measure_sigma_theta"});

      for (const auto & param : show_params)
      {
        if ("double" == param.get_type_name())
        {
          RCLCPP_INFO(this->get_logger(), "%s = %lf", param.get_name().c_str(), param.as_double());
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
    catch (const rclcpp::exceptions::ParameterNotDeclaredException& e)
    {
      RCLCPP_ERROR(this->get_logger(), "Load Params error: %s", e.what());
    }
  }
}