/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: LKF/LinearKalmanFilter.hpp
 * @Description: Linear Kalman Filter.
 *
 */

#ifndef KALMAN_FILTER_LINEAR_KALMAN_FILTER_HPP_
#define KALMAN_FILTER_LINEAR_KALMAN_FILTER_HPP_

#include "../KF/KalmanFilterBase.hpp"
#include "../Basic/StandardFilter.hpp"
#include "LinearSystemModel.hpp"
#include "LinearMeasurementModel.hpp"

namespace KalmanFilter
{
/**
 * @brief Linear Kalman Filter (LKF)
 *
 * This implementation is based upon 《控制之美[卷2] 最优化控制MPC与卡尔曼滤波器》 by 王天威、黄军魁 and
 * [An Introduction to the Kalman Filter](https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf)
 * by Greg Welch and Gary Bishop.
 *
 * @param StateType The vector-type of the system state (usually some type derived from Kalman::Vector)
 */
template<class StateType>
class LinearKalmanFilter : public KalmanFilterBase<StateType>,
                           public StandardFilter<StateType>
{
public:
    //! Kalman Filter base type
    using Base = KalmanFilterBase<StateType>;
    //! Standard Filter base type
    using StandardFilterBase = StandardFilter<StateType>;

    //! Numeric Scalar Type inherited from base
    using typename Base::T;

    //! State Type inherited from base
    using typename Base::State;

    //! Linear Measurement Model Type
    template<class Measurement, template<class> class CovarianceBase>
    using MeasurementModelType = LinearMeasurementModel<State, Measurement, CovarianceBase>;

    //! Linear System Model Type
    template<class Control, template<class> class CovarianceBase>
    using SystemModelType = LinearSystemModel<State, Control, CovarianceBase>;

protected:
    //! Kalman Gain Matrix Type
    template<class Measurement>
    using KalmanGain = KalmanGainMatrix<State, Measurement>;

protected:
    //! State Estimate
    using Base::x;
    //! State Covariance Matrix
    using StandardFilterBase::P;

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
    template<class Control, template<class> class Covariance>
    const State& predict(SystemModelType<Control, Covariance> & system_model, const std::chrono::milliseconds & sampling_time)
    {
        // predict state (without control)
        Control u;
        u.setZero();
        return predict(system_model, u, sampling_time);
    }

    /**
     * @brief Perform filter prediction step using control input \f$u\f$ and corresponding system model
     *
     * @param [in] s The System model
     * @param [in] u The Control input vector
     * @param [in] sampling_time The sampling time
     * @return The updated state estimate
     */
    template<class Control, template<class> class Covariance>
    const State& predict(SystemModelType<Control, Covariance> & s, const Control & u, const std::chrono::milliseconds & sampling_time)
    {
        // 1. Compute a priori state estimates
        // Update process noise covariance
        s.updateCovariance(sampling_time);
        // predict state
        x = s.f(x, u, sampling_time);

        // 2. Compute the a priori state estimation covariance matrix
        P  = ( s.A * P * s.A.transpose() ) + s.Q;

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
    const State& update(MeasurementModelType<Measurement, CovarianceBase>& m, const Measurement& z)
    {
        // 1. Compute Kalman gain K
        // Update measurement noise covariance
        m.updateCovariance(z);

        // Compute the numerator of the Kalman gain
        const auto numerator = P * m.H.transpose();
        // Compute the denominator of the Kalman gain
        const auto denominator = (m.H * P * m.H.transpose() ) + m.P;

        KalmanGain<Measurement> K = numerator * denominator.inverse();

        std::cout << "K:\n" << K << "\n";

        // 2. Compute a posteriori state estimates
        x += K * ( z - m.h( x ) );

        // 3. Updating the a posteriori state estimation error covariance matrix
        P -= K * m.H * P;

        // return updated state estimate
        return this->getState();
    }
};
}

#endif //KALMAN_FILTER_LINEAR_KALMAN_FILTER_HPP_
