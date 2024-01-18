/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: LKF/LinearSystemModel.hpp
 * @Description: Linear System Model.
 *
 */

#ifndef KALMAN_FILTER_LINEAR_SYSTEM_MODEL_HPP_
#define KALMAN_FILTER_LINEAR_SYSTEM_MODEL_HPP_

#include "../KF/SystemModel.hpp"

namespace KalmanFilter
{
template<class StateType>
class LinearKalmanFilter;

/**
 * @brief Abstract base class of all linear system models
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 * @param ControlType The vector-type of the control input (usually some type derived from KalmanFilter::Vector)
 * @param Covariance The class template used for covariance storage (must be either StandardCovariance or SquareRootCovariance)
 */
template<class StateType, class ControlType = Vector<typename StateType::Scalar, 0>, template<class> class Covariance = StandardCovariance>
class LinearSystemModel : public SystemModel<StateType, ControlType, Covariance>
{
    friend class LinearKalmanFilter<StateType>;
public:
    //! System model
    using Base = SystemModel<StateType, ControlType, Covariance>;
    //! System state type
    using typename Base::State;

    //! System control input type
    using typename Base::Control;


protected:
    //! System model Transition Matrix
    SystemTransformMatrix<State> A;

    //! System model Noise Matrix
    CovarianceMatrix<State> & Q = this->P;

    /**
     * Callback function for state-dependent update of CovarianceBase priori_P before each update step
     */
    virtual void updateCovariance(const std::chrono::milliseconds & sampling_time) = 0;

    LinearSystemModel()
    {
        A.setIdentity();
        Q.setIdentity();
    };
    ~LinearSystemModel() = default;
};
}

#endif //KALMAN_FILTER_LINEAR_SYSTEM_MODEL_HPP_
