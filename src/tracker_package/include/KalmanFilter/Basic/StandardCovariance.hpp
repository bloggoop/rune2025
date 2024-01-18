/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: Basic/StandardCovariance.hpp
 * @Description: Standard CovarianceBase Type.
 *
 */

#ifndef KALMAN_FILTER_STANDARD_COVARIANCE_HPP
#define KALMAN_FILTER_STANDARD_COVARIANCE_HPP

#include "Types.hpp"

namespace KalmanFilter
{
/**
     * @brief Abstract base class for standard (non-square root) filters and models
     *
     * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
     */
template<class StateType>
class StandardCovariance
{
protected:
    //! CovarianceBase Matrix
    CovarianceMatrix<StateType> P;

public:
    /**
     * Get covariance matrix
     */
    const CovarianceMatrix<StateType>& getCovariance() const { return P; }

    /**
     * Get covariance matrix (as square root)
     */
    CovarianceMatrixSquareRoot<StateType> getCovarianceSquareRoot() const
    {
        return CovarianceMatrixSquareRoot<StateType>(P);
    }

    /**
     * Set CovarianceBase Matrix
     */
    bool setCovariance(const CovarianceMatrix<StateType>& covariance)
    {
        P = covariance;
        return true;
    }

    /**
     * @brief Set CovarianceBase using Square Root
     *
     * @param cov_squareRoot Lower triangular Matrix representing the covariance
     *                      square root (i.e. P = LLˆT)
     */
    bool setCovarianceSquareRoot(const CovarianceMatrix<StateType>& cov_squareRoot)
    {
        CovarianceMatrixSquareRoot<StateType> S;
        S.setL(cov_squareRoot);
        P = S.reconstructedMatrix();
        return true;
    }

protected:
    StandardCovariance() { P.setIdentity(); }
};
}


#endif //KALMAN_FILTER_STANDARD_COVARIANCE_HPP
