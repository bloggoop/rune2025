/**
 * @file      Basic/Model.hpp
 * @brief     Abstract Base of Models
 * @details   Abstract base class of all models(system and measurement)
 * @author    Junzhe Zheng
 * @date      2024-02-08
 * @copyright Copyright (c) 2024 Junzhe Zheng zjz0@outlook.com
 */

#ifndef KALMAN_FILTER_MODEL_HPP
#define KALMAN_FILTER_MODEL_HPP

#include "KalmanFilterBase.hpp"
#include <chrono>

namespace KalmanFilter
{
/**
 * @brief Abstract base class of all system models
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 * @param ControlType The vector-type of the control input (usually some type derived from KalmanFilter::Vector)
 * @param CovarianceBase The class template used for covariance storage (must be either Covariance or SquareRootCovariance)
 * @param TimeUnitBase Time Unit
 */
template<class StateType, class ControlType = Vector<typename StateType::Scalar, 0>, typename TimeUnitBase = std::chrono::milliseconds, template<typename> typename CovarianceBase = Covariance>
class SystemModel : public CovarianceBase<StateType>
{
  static_assert(StateType::RowsAtCompileTime == Eigen::Dynamic || StateType::RowsAtCompileTime > 0,
  "State vector must contain at least 1 element or be dynamic");
  static_assert(ControlType::RowsAtCompileTime == Eigen::Dynamic || ControlType::RowsAtCompileTime >= 0,
  "Control vector must contain at least 0 elements or be dynamic");
  static_assert(std::is_same<typename StateType::Scalar, typename ControlType::Scalar>::value,
  "State and Control scalar types must be identical");
public:
  //! System state type
  using State = StateType;

  //! System control input type
  using Control = ControlType;

  //! Time Unit
  using TimeUnit = TimeUnitBase;
public:
  /**
   * @brief Discrete state transition function
   *
   * Computes the predicted system state in the next time-step
   * given the current state x and the control input u
   *
   * @param [in] x The system state in current time-step
   * @param [in] u The control vector input
   * @param [in] sampling_time The sampling time
   * @returns The (predicted) system state in the next time-step
   */
  virtual State f(const State& x, const Control& u, const TimeUnit& sampling_time) const = 0;

protected:
  SystemModel() = default;
  virtual ~SystemModel() = default;
};

/**
 * @brief Abstract base class of all measurement models
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 * @param MeasurementType The vector-type of the measurement (usually some type derived from KalmanFilter::Vector)
 * @param CovarianceBase The class template used for covariance storage (must be either StandardCovariance or SquareRootCovariance)
 */
template<class StateType, class MeasurementType, template<typename> typename CovarianceBase = Covariance>
class MeasurementModel : public CovarianceBase<MeasurementType>
{
  static_assert(StateType::RowsAtCompileTime > 0,
  "State vector must contain at least 1 element");
  static_assert(MeasurementType::RowsAtCompileTime > 0,
  "Measurement vector must contain at least 1 element");
  static_assert(std::is_same<typename StateType::Scalar, typename MeasurementType::Scalar>::value,
  "State and Measurement scalar types must be identical");
public:
  //! System state type
  using State = StateType;

  //! Measurement vector type
  using Measurement = MeasurementType;
public:
  /**
   * Measurement Model Function h
   *
   * Predicts the estimated measurement value given the current state estimate x
   */
  virtual Measurement h(const State& x) const = 0;

protected:
  MeasurementModel() = default;
  virtual ~MeasurementModel() = default;
};
}

#endif // KALMAN_FILTER_MODEL_HPP
