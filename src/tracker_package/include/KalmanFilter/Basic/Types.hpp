/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: Basic/Types.hpp
 * @Description: Define some custom Types.
 *
 */
#ifndef KALMAN_FILTER_BASIC_TYPES_HPP
#define KALMAN_FILTER_BASIC_TYPES_HPP

#include "Matrix.hpp"

namespace KalmanFilter
{
/**
 * @class KalmanFilter::SquareMatrix
 * @brief Template type representing a square matrix
 * @param T The numeric scalar type
 * @param N The Matrix dimension
 */
template<typename T, int N>
using SquareMatrix = Matrix<T, N, N>;

/**
 * @class KalmanFilter::CovarianceMatrix
 * @brief Template type for covariance matrix
 * @param Type The vector type for which to generate a covariance (usually a state or measurement type)
 */
template<class Type>
using CovarianceMatrix = SquareMatrix<typename
    Type::Scalar,
    Type::RowsAtCompileTime>;

/**
 * @class KalmanFilter::CovarianceMatrixSquareRoot
 * @brief Template type for covariance matrix square roots
 * @param Type The vector type for which to generate a covariance (usually a state or measurement type)
 */
template<class Type>
using CovarianceMatrixSquareRoot = Cholesky<CovarianceMatrix<Type> >;

/**
 * @class KalmanFilter::KalmanGainMatrix
 * @brief Template type of Kalman Gain
 * @param State The system state type
 * @param Measurement The measurement type
 */
template<class State, class Measurement>
using KalmanGainMatrix = Matrix<typename
    State::Scalar,
    State::RowsAtCompileTime,
    Measurement::RowsAtCompileTime>;

/**
 * @class KalmanFilter::SystemTransformMatrix
 * @brief Template type for SystemTransformMatrix matrix
 * @param Type The vector type for which to generate a SystemTransformMatrix matrices (usually a state or measurement type)
 */
template<class Type>
using SystemTransformMatrix = SquareMatrix<typename
    Type::Scalar,
    Type::RowsAtCompileTime>;

/**
 * @class KalmanFilter::MeasurementTransformMatrix
 * @brief Template type of MeasurementTransform matrix
 * @param State The system state type
 * @param Measurement The measurement type
 */
template<class State, class Measurement>
using MeasurementTransformMatrix = Matrix<typename
    State::Scalar,
    Measurement::RowsAtCompileTime,
    State::RowsAtCompileTime>;

/**
 * @class KalmanFilter::Jacobian
 * @brief Template type of jacobian of A w.r.t. B
 */
template<class A, class B>
using Jacobian = Matrix<typename
    A::Scalar,
    A::RowsAtCompileTime,
    B::RowsAtCompileTime>;
}

#endif //KALMAN_FILTER_BASIC_TYPES_HPP
