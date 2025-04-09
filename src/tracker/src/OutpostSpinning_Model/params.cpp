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

      using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
      using P = rclcpp::ParameterValue;

      const ParamsMap params{
        {"debug",                                           P(false)},
        {"outpost_model_process_sigma_x",                   P(0.0)},
        {"outpost_model_process_sigma_y",                   P(0.0)},
        {"outpost_model_process_sigma_theta",               P(0.0)},
        {"outpost_model_measure_sigma_x",                   P(0.0)},
        {"outpost_model_measure_sigma_alpha",               P(0.0)},
        {"outpost_model_measure_sigma_beta",                P(0.0)},
        {"outpost_model_measure_sigma_theta",               P(0.0)},
        {"pub_odom_units_topic_name",                       P("")},
        {"pub_odom_tracked_units_topic_name",               P("")},
        {"sub_camera_units_topic_name",                     P("")},
        {"sub_odom_units_topic_name",                       P("")},
        {"sub_camera2odom_topic_name",                      P("")}
      };

      declare_parameters("", params);

      debug_ = this->get_parameter("debug").as_bool();
    }
    catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException& e)
    {
      RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
      exit(101);
    }
  }
  void OutpostSpinning_Model::paramsUpdater()
  {
    debug_ = this->get_parameter("debug").as_bool();
  }
  void OutpostSpinning_Model::checkParams()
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
    catch(const rclcpp::exceptions::ParameterNotDeclaredException& e)
    {
      RCLCPP_ERROR(get_logger(), "Load Params error: %s", e.what());
      exit(101);
    }
  }
}