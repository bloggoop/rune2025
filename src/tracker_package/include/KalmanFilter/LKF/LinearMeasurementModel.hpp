/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: LKF/LinearMeasurementModel.hpp
 * @Description: Linear Measurement Model.
 *
 */

#ifndef KALMAN_FILTER_LINEAR_MEASUREMENT_MODEL_HPP_
#define KALMAN_FILTER_LINEAR_MEASUREMENT_MODEL_HPP_

#include "../KF/MeasurementModel.hpp"

namespace KalmanFilter
{
template<class StateType>
class LinearKalmanFilter;
/**
 * @brief Abstract base class of all linear measurement models
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 * @param MeasurementType The vector-type of the measurement (usually some type derived from KalmanFilter::Vector)
 * @param Covariance The class template used for covariance storage (must be either StandardCovariance or SquareRootCovariance)
 */
template<class StateType, class MeasurementType, template<class> class CovarianceBase = StandardCovariance>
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
    MeasurementTransformMatrix<State, Measurement> H;

    //! Measurement model Noise Matrix
    CovarianceMatrix<Measurement> & R = this->P;


    /**
     * Callback function for state-dependent update of CovarianceBase H and R before each update step
     */
    virtual void updateCovariance(const MeasurementType& m)
    {
        // No update by default
        (void)m;
    }
protected:
    LinearMeasurementModel()
    {
        H.setIdentity();
        R.setIdentity();
    }
    ~LinearMeasurementModel() = default;
};
}

#endif //KALMAN_FILTER_LINEAR_MEASUREMENT_MODEL_HPP_
