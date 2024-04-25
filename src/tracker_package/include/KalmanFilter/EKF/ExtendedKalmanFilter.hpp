/**
 * @file      EKF/ExtendedKalmanFilter.hpp
 * @brief     Extended Kalman Filter Abstract Base
 * @details   Abstract base class for all Extended Kalman Filters
 * @author    Junzhe Zheng
 * @date      2024-02-10
 * @copyright Copyright (c) 2024 Junzhe Zheng zjz0@outlook.com
 */
#ifndef KALMAN_EXTENDED_KALMAN_FILTER_HPP_
#define KALMAN_EXTENDED_KALMAN_FILTER_HPP_

#include "../Basic/KalmanFilterBase.hpp"
#include "LinearizedModel.hpp"
#include <chrono>
#include <iostream>

namespace KalmanFilter
{
/**
 * @brief Extended Kalman Filter (EKF)
 *
 * This implementation is based upon [An Introduction to the Kalman Filter](https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf)
 * by Greg Welch and Gary Bishop.
 *
 * @param StateType The vector-type of the system state (usually some type derived from Kalman::Vector)
 */
template<class StateType>
class ExtendedKalmanFilter : public KalmanFilterBase<StateType>,
                             public Covariance<StateType>
{
  public:
  //! Kalman Filter base type
  using KalmanBase = KalmanFilterBase<StateType>;
  //! Covariance base type
  using CovarianceBase = Covariance<StateType>;

  //! Numeric Scalar Type inherited from base
  using typename KalmanBase::T;

  //! State Type inherited from base
  using typename KalmanBase::State;

  //! Linearized Measurement Model Type
  template<class Measurement, template<class> class CovarianceBase>
  using MeasurementModelType = LinearizedMeasurementModel<State, Measurement, CovarianceBase>;

  //! Linearized System Model Type
  template<class Control, typename TimeUnitBase, template<class> class CovarianceBase>
  using SystemModelType = LinearizedSystemModel<State, Control, TimeUnitBase, CovarianceBase>;

protected:
  //! Kalman Gain Matrix Type
  template<class Measurement>
  using KalmanGain = KalmanFilter::KalmanGain<State, Measurement>;

protected:
  //! State Estimate
  using KalmanBase::x;
  //! State Covariance Matrix
  using CovarianceBase::P;

public:
  /**
   * @brief Constructor
   */
  ExtendedKalmanFilter()
  {
    // Setup state and covariance
    P.setIdentity();
  }

  /**
   * @brief Perform filter prediction step using system model and no control input (i.e. \f$ u = 0 \f$)
   *
   * @param [in] s The System model
   * @param [in] sampling_time The sampling time
   * @return The updated state estimate
   */
  template<class Control, typename TimeUnitBase, template<class> class CovarianceBase>
  const State& predict(SystemModelType<Control, TimeUnitBase, CovarianceBase>& s, const TimeUnitBase& sampling_time)
  {
    // predict state (without control)
    Control u;
    u.setZero();
    return predict(s, u, sampling_time);
  }

  /**
   * @brief Perform filter prediction step using control input \f$u\f$ and corresponding system model
   *
   * @param [in] s The System model
   * @param [in] u The Control input vector
   * @param [in] sampling_time The sampling time
   * @return The updated state estimate
   */
  template<class Control, typename TimeUnitBase, template<class> class CovarianceBase>
  const State& predict(SystemModelType<Control, TimeUnitBase, CovarianceBase>& s, const Control& u, const TimeUnitBase& sampling_time)
  {
    s.updateJacobians(x, u, sampling_time);
    
    // predict state
    x = s.f(x, u, sampling_time);

    // predict covariance
    P  = ( s.F * P * s.F.transpose() ) + ( s.W * s.getCovariance() * s.W.transpose() );

    // return state prediction
    return this->getState();
  }

  /**
   * @brief Perform filter update step using measurement \f$z\f$ and corresponding measurement model
   *
   * @param [in] m The Measurement model
   * @param [in] z The measurement vector
   * @return The updated state estimate
   */
  template<class Measurement, template<class> class CovarianceBase>
  const State& update(MeasurementModelType<Measurement, CovarianceBase>& m, const Measurement& z)
  {
    m.updateJacobians( x, z );

    // COMPUTE KALMAN GAIN
    // compute innovation covariance
    CovarianceMatrix<Measurement> S = ( m.H * P * m.H.transpose() ) + ( m.V * m.getCovariance() * m.V.transpose() );

    // compute kalman gain
    KalmanGain<Measurement> K = P * m.H.transpose() * S.inverse();

    // UPDATE STATE ESTIMATE AND COVARIANCE
    // Update state using computed kalman gain and innovation
    x += K * ( z - m.h( x ) );

    // Update covariance
    P -= K * m.H * P;

    // return updated state estimate
    return this->getState();
  }
};
}

#endif // KALMAN_EXTENDED_KALMAN_FILTER_HPP_
