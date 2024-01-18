/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: KF/SystemModel.hpp
 * @Description: System Model.
 *
 */

#ifndef KALMAN_FILTER_SYSTEM_MODEL_HPP_
#define KALMAN_FILTER_SYSTEM_MODEL_HPP_

#include "../Basic/Matrix.hpp"
#include "../Basic/StandardCovariance.hpp"
#include <chrono>

namespace KalmanFilter
{
/**
 * @brief Abstract base class of all system models
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 * @param ControlType The vector-type of the control input (usually some type derived from KalmanFilter::Vector)
 * @param Covariance The class template used for covariance storage (must be either StandardCovariance or SquareRootCovariance)
 */
template<class StateType, class ControlType = Vector<typename StateType::Scalar, 0>, template<class> class Covariance = StandardCovariance>
class SystemModel : public Covariance<StateType>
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

public:
    /**
     * @brief Discrete state transition function
     *
     * Computes the predicted system state in the next time-step
     * given the current state x and the control input u
     *
     * @param [in] x The system state in current time-step
     * @param [in] u The control vector input
     * @param [in] dt The sampling time
     * @returns The (predicted) system state in the next time-step
     */
    virtual State f(const State& x, const Control& u, std::chrono::milliseconds dt) const = 0;

protected:

    SystemModel() = default;
    virtual ~SystemModel() = default;
};
}

#endif //KALMAN_FILTER_SYSTEM_MODEL_HPP_
