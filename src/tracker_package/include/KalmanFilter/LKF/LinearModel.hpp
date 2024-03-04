/**
 * @file      LKF/LinearModel.hpp
 * @brief     Abstract Base of Linear Models
 * @details   Abstract base class of all Linear models(system and measurement)
 * @author    Junzhe Zheng
 * @date      2024-02-10
 * @copyright Copyright (c) 2024 Junzhe Zheng zjz0@outlook.com
 */
#ifndef KALMAN_FILTER_LINEAR_MODEL_HPP
#define KALMAN_FILTER_LINEAR_MODEL_HPP

#include "../Basic/Model.hpp"

namespace KalmanFilter
{
template<class StateType>
class LinearKalmanFilter;

/**
 * @brief Abstract base class of all linear system models
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 * @param ControlType The vector-type of the control input (usually some type derived from KalmanFilter::Vector)
 * @param TimeUnitBase Time Unit
 * @param CovarianceBase The class template used for covariance storage (must be either StandardCovariance or SquareRootCovariance)
 */
template<class StateType, class ControlType = Vector<typename StateType::Scalar, 0>, typename TimeUnitBase = std::chrono::milliseconds, template<typename> typename CovarianceBase = Covariance>
class LinearSystemModel : public SystemModel<StateType, ControlType, TimeUnitBase, CovarianceBase>
{
  friend class LinearKalmanFilter<StateType>;

public:
  //! System model
  using Base = SystemModel<StateType, ControlType, TimeUnitBase, CovarianceBase>;
  //! System state type
  using typename Base::State;

  //! System control input type
  using typename Base::Control;

  using typename Base::TimeUnit;

protected:
  //! System model Transition Matrix
  SystemTransform<State> F = SystemTransform<State>::Identity();

  /**
  * Callback function for state-dependent update of TransformMatrix before each predict step
  */
  virtual void updateTransform(const TimeUnit& sampling_time) = 0;

  /**
   * Callback function for state-dependent update of CovarianceBase priori_P before each update step
   */
  virtual void updateCovariance(const TimeUnit& sampling_time) = 0;

  LinearSystemModel()
  {
    this->P.setIdentity();
  };

  ~LinearSystemModel() = default;
};

/**
 * @brief Abstract base class of all linear measurement models
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 * @param MeasurementType The vector-type of the measurement (usually some type derived from KalmanFilter::Vector)
 * @param CovarianceBase The class template used for covariance storage (must be either StandardCovariance or SquareRootCovariance)
 */
template<class StateType, class MeasurementType, template<typename> typename CovarianceBase = Covariance>
class LinearMeasurementModel : public MeasurementModel<StateType, MeasurementType, CovarianceBase>
{
  friend class LinearKalmanFilter<StateType>;
public:
  //! Measurement model base
  using Base = MeasurementModel<StateType, MeasurementType, CovarianceBase>;

  //! System state type
  using typename Base::State;

  //! Measurement vector type
  using typename Base::Measurement;

protected:
  //! Measurement model Transition Matrix
  MeasurementTransform<State, Measurement> H = MeasurementTransform<State, Measurement>::Identity();

  /**
   * Callback function for state-dependent update of CovarianceBase H and R before each update step
   */
  virtual void updateCovariance(const Measurement& m) = 0;
protected:
  LinearMeasurementModel() = default;
  ~LinearMeasurementModel() = default;
};

}


#endif // KALMAN_FILTER_LINEAR_MODEL_HPP
