/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: Basic/StandardFilter.hpp
 * @Description: Standard Filter Type.
 *
 */

#ifndef KALMAN_FILTER_STANDARD_FILTER_HPP_
#define KALMAN_FILTER_STANDARD_FILTER_HPP_

#include "StandardCovariance.hpp"

namespace KalmanFilter
{
/**
 * @brief Abstract base class for standard (non-square root) filters
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 */
template<class StateType>
class StandardFilter : public StandardCovariance<StateType>
{
protected:
    //! CovarianceBase matrix
    using StandardCovariance<StateType>::P;
};
}

#endif //KALMAN_FILTER_STANDARD_FILTER_HPP_
