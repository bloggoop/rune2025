/**
 * @file      LKF/LinearKalmanFilter.hpp
 * @brief     Linear Kalman Filter Abstract Base
 * @details   Abstract base class for all Linear Kalman Filters
 * @author    Junzhe Zheng
 * @date      2024-02-10
 * @copyright Copyright (c) 2024 Junzhe Zheng zjz0@outlook.com
 */

#ifndef KALMAN_FILTER_LINEAR_KALMAN_FILTER_HPP
#define KALMAN_FILTER_LINEAR_KALMAN_FILTER_HPP

#include "LinearModel.hpp"
#include "../Basic/KalmanFilterBase.hpp"
#include <chrono>

namespace KalmanFilter
{
template<typename StateType>
class LinearKalmanFilter : public KalmanFilterBase<StateType>,
                           public Covariance<StateType>
{
public:
  //! Kalman Filter base type
  using Base = KalmanFilterBase<StateType>;
  //! Covariance base type
  using CovarianceBase = Covariance<StateType>;

  //! Numeric Scalar Type inherited from base
  using typename Base::T;

  //! State Type inherited from base
  using typename Base::State;

  //! Linear Measurement Model Type
  template<class Measurement, template<class> class CovarianceBase>
  using MeasurementModelType = LinearMeasurementModel<State, Measurement, CovarianceBase>;

  //! Linear System Model Type
  template<class Control, typename TimeUnitBase, template<class> class CovarianceBase>
  using SystemModelType = LinearSystemModel<State, Control, TimeUnitBase, CovarianceBase>;

protected:
  //! Kalman Gain Matrix Type
  template<class Measurement>
  using KalmanGain = KalmanGain<State, Measurement>;

  //! State Estimate
  using Base::x;
  //! State Covariance Matrix
  using CovarianceBase::P;
public:
  /**
   * @brief Constructor
   */
  LinearKalmanFilter()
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
  template<class Control, typename TimeUnitBase, template<typename> typename Covariance>
  const State&
  predict(SystemModelType<Control, TimeUnitBase, Covariance>& s, const TimeUnitBase& sampling_time)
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
  const State&
  predict(SystemModelType<Control, TimeUnitBase, CovarianceBase> & s, const Control & u, const TimeUnitBase& sampling_time)
  {
    // 1. Compute a priori state estimates
    // Update process transform
    s.updateTransform(sampling_time);
    // Update process noise covariance
    s.updateCovariance(sampling_time);
    // predict state
    x = s.f(x, u, sampling_time);

    // 2. Compute the a priori state estimation covariance matrix
    P = (s.F * P * s.F.transpose()) + s.getCovariance();

    // return state
    return this->getState();
  }

  /**
   * @brief Perform filter update step using measurement z and corresponding measurement model
   *
   * @param [in] m The Measurement model
   * @param [in] z The measurement vector
   * @param [in] sampling_time The sampling time
   * @return The updated state estimate
   */
  template<class Measurement, template<class> class CovarianceBase>
  const State&
  update(MeasurementModelType<Measurement, CovarianceBase>& m, const Measurement& z)
  {
    // 1. Compute Kalman gain K
    // Update measurement noise covariance
    m.updateCovariance(z);

    // Compute the Kalman gain
    KalmanGain<Measurement> K = (P * m.H.transpose()) * ((m.H * P * m.H.transpose()) + m.getCovariance()).inverse();

    // 2. Compute a posteriori state estimates
    x += K * (z - m.h(x));

    // 3. Updating the a posteriori state estimation error covariance matrix
    P -= K * m.H * P;

    // return updated state estimate
    return this->getState();
  }
};
}


#endif // KALMAN_FILTER_LINEAR_KALMAN_FILTER_HPP
