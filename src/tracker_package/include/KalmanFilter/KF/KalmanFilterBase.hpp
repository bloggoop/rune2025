/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: KF/KalmanFilterBase.hpp
 * @Description: Kalman Filter Base.
 *
 */

#ifndef KALMAN_FILTER_KALMAN_FILTER_BASE_HPP_
#define KALMAN_FILTER_KALMAN_FILTER_BASE_HPP_

#include "../Basic/Types.hpp"

namespace KalmanFilter
{
/**
 * @brief Abstract base class for all Kalman Filters
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 */
template<class StateType>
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
     * Get current state estimate
     */
    const State & getState() const { return x; }

    /**
     * Set current state estimate
     */
     void setState(const State & state) { x = state; };

    /**
     * @brief Initialize state
     * @param initialState The initial state of the system
     */
    void init(const State & initial_state) { x = initial_state; }
protected:
    /**
     * @brief Protected constructor
     */
    explicit KalmanFilterBase() = default;
};
}

#endif //KALMAN_FILTER_KALMAN_FILTER_BASE_HPP_
