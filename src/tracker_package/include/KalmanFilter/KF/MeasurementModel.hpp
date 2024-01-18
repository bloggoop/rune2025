/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: KF/MeasurementModel.hpp
 * @Description: Measurement Model.
 *
 */

#ifndef KALMAN_FILTER_MEASUREMENT_MODEL_HPP_
#define KALMAN_FILTER_MEASUREMENT_MODEL_HPP_

#include <type_traits>
#include "../Basic/StandardCovariance.hpp"

namespace KalmanFilter
{
/**
 * @brief Abstract base class of all measurement models
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 * @param MeasurementType The vector-type of the measurement (usually some type derived from KalmanFilter::Vector)
 * @param Covariance The class template used for covariance storage (must be either StandardCovariance or SquareRootCovariance)
 */
template<class StateType, class MeasurementType, template<class> class Covariance = StandardCovariance>
class MeasurementModel : public Covariance<MeasurementType>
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
    explicit MeasurementModel() = default;
    virtual ~MeasurementModel() = default;
};
}

#endif //KALMAN_FILTER_MEASUREMENT_MODEL_HPP_
