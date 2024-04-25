/*
* @Author: Vergissmeinnicht zjz0@outlook.com
* @Date: 2024-01-06 11:00:00
* @LastEditors: Vergissmeinnicht zjz0@outlook.com
* @LastEditTime: 2024-01-06 11:00:00
* @FilePath: src/tracker_package/include/tracker_package/tracker_node.hpp
* @Description: Tracker Node.
*
* Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
*/

#ifndef TRACKER_PACKAGE__ARMOR_TRACKER_HPP_
#define TRACKER_PACKAGE__ARMOR_TRACKER_HPP_

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "KalmanFilter/LKF/LinearKalmanFilter.hpp"
#include "tracker_package/CV_Model.hpp"

namespace rm
{
enum class TargetStatus
{
  LOST,
  TRACK
};
class ArmorTracker
{
public:
  using T = double;
  using State = CV_Model::State<T>;
  using SystemModel = CV_Model::SystemModel<T>;
  using PositionMeasurement = CV_Model::PositionMeasurement<T>;
  using PositionMeasurementModel = CV_Model::PositionMeasurementModel<T>;
  using LKF = KalmanFilter::LinearKalmanFilter<State>;
private:
  SystemModel::SystemModelNoise system_model_noise_;
  PositionMeasurementModel::MeasurementModelNoise measurement_model_noise_;
public:
  TargetStatus target_status = TargetStatus::LOST;
  rclcpp::Time time_stamp;
  std::string label;
  std::string size;
  geometry_msgs::msg::Pose last_camera_frame_pose;
  // geometry_msgs::msg::Pose last_odom_frame_pose;
  tf2::Quaternion last_odom_frame_q = tf2::Quaternion(0, 0, 0, 1);
  std::shared_ptr<SystemModel> system_model;
  std::shared_ptr<PositionMeasurementModel> position_measurement_model;
  std::shared_ptr<LKF> lkf;
  int out_data_count = 0;


public:
  ArmorTracker(
    const State & initial_x,
    SystemModel::SystemModelNoise system_model_noise,
    PositionMeasurementModel::MeasurementModelNoise measurement_model_noise)
    : system_model_noise_(std::move(system_model_noise)),
      measurement_model_noise_(std::move(measurement_model_noise))
  {
    system_model               = std::make_shared<SystemModel>(system_model_noise_);
    position_measurement_model = std::make_shared<PositionMeasurementModel>(measurement_model_noise_);
    lkf                        = std::make_shared<KalmanFilter::LinearKalmanFilter<State>>();
    KalmanFilter::SquareMatrix<T, 6> initial_Q;
    initial_Q <<
      1e-7, 0,    0,    0,    0,    0,
      0,    5e-4, 0,    0,    0,    0,
      0,    0,    1e-7, 0,    0,    0,
      0,    0,    0,    5e-4, 0,    0,
      0,    0,    0,    0,    1e-7, 0,
      0,    0,    0,    0,    0,    5e-4;
    system_model->setCovariance(initial_Q);
    lkf->init(initial_x);
    KalmanFilter::SquareMatrix<T, 6> initial_P;
    initial_P <<
        1e-3, 0,    0,    0,    0,    0,
        0,    1e-1, 0,    0,    0,    0,
        0,    0,    1e-3, 0,    0,    0,
        0,    0,    0,    1e-1, 0,    0,
        0,    0,    0,    0,    1e-3, 0,
        0,    0,    0,    0,    0,    1e-1;
    lkf->setCovariance(initial_P);
  }

  void reset()
  {
    system_model.reset();
    position_measurement_model.reset();
    lkf.reset();
    system_model               = std::make_shared<SystemModel>(system_model_noise_);
    position_measurement_model = std::make_shared<PositionMeasurementModel>(measurement_model_noise_);
    lkf                        = std::make_shared<KalmanFilter::LinearKalmanFilter<State>>();
    KalmanFilter::SquareMatrix<T, 6> initial_Q;
    initial_Q <<
      1e-7, 0,    0,    0,    0,    0,
      0,    5e-4, 0,    0,    0,    0,
      0,    0,    1e-7, 0,    0,    0,
      0,    0,    0,    5e-4, 0,    0,
      0,    0,    0,    0,    1e-7, 0,
      0,    0,    0,    0,    0,    5e-4;
    system_model->setCovariance(initial_Q);
    State initial_x;
    initial_x.x() = 0.0;
    initial_x.y() = 0.0;
    initial_x.z() = 0.0;
    initial_x.dx() = 0.0;
    initial_x.dy() = 0.0;
    initial_x.dz() = 0.0;
    lkf->init(initial_x);
    KalmanFilter::SquareMatrix<T, 6> initial_P;
    initial_P <<
        1e-3, 0,    0,    0,    0,    0,
        0,    1e-1, 0,    0,    0,    0,
        0,    0,    1e-3, 0,    0,    0,
        0,    0,    0,    1e-1, 0,    0,
        0,    0,    0,    0,    1e-3, 0,
        0,    0,    0,    0,    0,    1e-1;
    lkf->setCovariance(initial_P);
  }

  bool is_normal()
  {
    if (lkf->getState().array().isNaN().any())
    {
      return false;
    }
    if (system_model->getCovariance().array().isNaN().any())
    {
      return false;
    }
    if (position_measurement_model->getCovariance().array().isNaN().any())
    {
      return false;
    }
    if (lkf->getCovariance().array().isNaN().any())
    {
      return false;
    }
    return true;
  }

  void updateNoise(
    const SystemModel::SystemModelNoise& system_model_noise,
    const PositionMeasurementModel::MeasurementModelNoise& position_measurement_noise)
  {
    system_model->setNoise(system_model_noise);
    position_measurement_model->setNoise(position_measurement_noise);
  }

  void update(
    const std::chrono::microseconds& dt,
    const PositionMeasurement& z)
  {
    lkf->predict(*system_model, dt);
    lkf->update(*position_measurement_model, z);
  }

  ~ArmorTracker() = default;
};

}  // namespace rm

#endif  // TRACKER_PACKAGE__ARMOR_TRACKER_HPP_