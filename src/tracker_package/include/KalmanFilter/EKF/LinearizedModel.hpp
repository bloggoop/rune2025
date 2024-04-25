//
// Created by ZJZ0 on 2024/2/9.
//

#ifndef KALMAN_FILTER_LINEARIZED_MODEL_HPP
#define KALMAN_FILTER_LINEARIZED_MODEL_HPP

#include "../Basic/Model.hpp"

namespace KalmanFilter
{
template<class StateType>
class ExtendedKalmanFilter;

/**
     * @brief Abstract base class of all linearized (first order taylor expansion) system models
     *
     * @param StateType The vector-type of the system state (usually some type derived from Kalman::Vector)
     * @param ControlType The vector-type of the control input (usually some type derived from Kalman::Vector)
     * @param CovarianceBase The class template used for covariance storage (must be either StandardBase or SquareRootBase)
     */
template<class StateType, class ControlType = Vector<typename StateType::Scalar, 0>, typename TimeUnitBase = std::chrono::microseconds, template<typename> typename CovarianceBase = Covariance>
class LinearizedSystemModel : public SystemModel<StateType, ControlType, TimeUnitBase, CovarianceBase>
{
  friend class ExtendedKalmanFilter<StateType>;
//  friend class SquareRootExtendedKalmanFilter<StateType>;
public:
  //! System model base
  using Base = SystemModel<StateType, ControlType, TimeUnitBase, CovarianceBase>;

  //! System state type
  using typename Base::State;

  //! System control input type
  using typename Base::Control;

  //! Time Unit
  using TimeUnit = TimeUnitBase;

protected:
  //! System model jacobian
  Jacobian<State, State> F;
  //! System model noise jacobian
  Jacobian<State, State> W;

  /**
   * Callback function for state-dependent update of Jacobi-matrices F and W before each update step
   */
  virtual void updateJacobians(const State& x, const Control& u, const TimeUnit& sampling_time)
  {
    // No update by default
    (void)x;
    (void)u;
    (void)sampling_time;
  }
protected:
  LinearizedSystemModel()
  {
    F.setIdentity();
    W.setIdentity();
  };
  ~LinearizedSystemModel()  = default;
};

/**
     * @brief Abstract base class of all linearized (first order taylor expansion) measurement models
     *
     * @param StateType The vector-type of the system state (usually some type derived from Kalman::Vector)
     * @param MeasurementType The vector-type of the measurement (usually some type derived from Kalman::Vector)
     * @param CovarianceBase The class template used for covariance storage (must be either StandardBase or SquareRootBase)
     */
template<class StateType, class MeasurementType, template<typename> typename CovarianceBase = Covariance>
class LinearizedMeasurementModel : public MeasurementModel<StateType, MeasurementType, CovarianceBase>
{
  friend class ExtendedKalmanFilter<StateType>;
//  friend class SquareRootExtendedKalmanFilter<StateType>;
public:
  //! Measurement model base
  using Base = MeasurementModel<StateType, MeasurementType, CovarianceBase>;

  //! System state type
  using typename Base::State;

  //! Measurement vector type
  using typename Base::Measurement;

protected:
  //! Measurement model jacobian
  Jacobian<Measurement, State> H = Jacobian<Measurement, State>::Identity();
  //! Measurement model noise jacobian
  Jacobian<Measurement, Measurement> V = Jacobian<Measurement, Measurement>::Identity();

  /**
   * Callback function for state-dependent update of Jacobi-matrices H and V before each update step
   */
  virtual void updateJacobians( const State& x, const Measurement& m)
  {
    // No update by default
    (void)x;
    (void)m;
  }
protected:
  LinearizedMeasurementModel() = default;
  ~LinearizedMeasurementModel() = default;
};
}

#endif // KALMAN_FILTER_LINEARIZED_MODEL_HPP
