#include "prediction/prediction_node.hpp"

namespace rune
{
  void PredictionNode::declareParams(){
    try
    {
      // predict_params_->rune_radius_ = this-><double>("RuneRadius", predict_params_->RuneRadius);
      predict_params_->time_offset_  = this->declare_parameter<double>("TimeOffset", predict_params_->time_offset_);
      predict_params_->bullet_speed_ = this->declare_parameter<double>("BulletSpeed", predict_params_->bullet_speed_);
      predict_params_->pre_angle_offset_ = this->declare_parameter<double>("PreAngleOffset", predict_params_->pre_angle_offset_);
      RCLCPP_INFO(this->get_logger(), "rune/PredictionNode declareParams success");
    }
    catch(const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "OpenVINO declareParams error: %s", e.what());
    }
  }

  void PredictionNode::updateParams(){
    try
    {
      predict_params_->rune_radius_ = this->get_parameter("RuneRadius").as_double();
      predict_params_->time_offset_ = this->get_parameter("TimeOffset").as_double();
      predict_params_->bullet_speed_ = this->get_parameter("BulletSpeed").as_double();
      predict_params_->pre_angle_offset_ = this->get_parameter("PreAngleOffset").as_double();
      // RCLCPP_INFO(this->get_logger(), "OpenVINO updateParams success");
    }
    catch(const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(),"OpenVINO updateParams error: %s", e.what());
    }
  }
}




