/**
 * @file      Basic/KalmanFilterBase.hpp
 * @brief     Kalman Filter Abstract Base
 * @details   Abstract base class for all Kalman Filters
 * @author    Junzhe Zheng
 * @date      2024-02-08
 * @copyright Copyright (c) 2024 Junzhe Zheng zjz0@outlook.com
 */

#ifndef KALMAN_FILTER_KALMAN_FILTER_BASE_HPP
#define KALMAN_FILTER_KALMAN_FILTER_BASE_HPP

#include "Types.hpp"

namespace KalmanFilter
{
/**
 * @brief Abstract base class for all Kalman Filters
 * @namespace KalmanFilter
 * @class KalmanFilterBase
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 */
template<typename StateType>
class KalmanFilterBase
{
  static_assert(StateType::RowsAtCompileTime > 0,
  "State vector must contain at least 1 element");
  static_assert(StateType::ColsAtCompileTime == 1,
  "State type must be a column vector");
public:
  //! Numeric scalar type
  using T = typename StateType::Scalar;

  //! Type of the state vector
  using State = StateType;

protected:
  //! Estimated state
  State x;
public:
  /**
   * @brief Get current state estimate
   * @return Estimated state
   */
  const State& getState() const { return x; }

  /**
   * @brief Set current state estimate
   * @param state Estimated state
   */
  void setState(const State& state) { x = state; };

  /**
   * @brief Initialize state
   * @param initial_state The initial state of the system
   */
  void init(const State& initial_state) { x = initial_state; }
protected:
  /**
   * @brief Protected constructor
   */
  KalmanFilterBase() = default;
};
}
#endif // KALMAN_FILTER_KALMAN_FILTER_BASE_HPP
