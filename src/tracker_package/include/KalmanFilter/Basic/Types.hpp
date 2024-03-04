/**
 * @file      Basic/Types.hpp
 * @brief     Basic type of Kalman filter
 * @details   Defines the Basic type of Kalman Filter
 * @author    Junzhe Zheng
 * @date      2024-02-08
 * @copyright Copyright (c) 2024 Junzhe Zheng zjz0@outlook.com
 */

#ifndef KALMAN_FILTER_TYPES_HPP
#define KALMAN_FILTER_TYPES_HPP

#include <Eigen/Dense>

#ifndef KALMAN_VECTOR
/**
 * @brief Quick Definition of Class Basis Functions
 * @param NAME_SPACE Namespace
 * @param NAME Class name
 * @param T The numeric scalar type
 * @param N The vector dimension
 */
#define KALMAN_VECTOR(NAME_SPACE, NAME, T, N)                                                                       \
    using Base = NAME_SPACE::Vector<T, N>;                                                            \
    using typename Base::Scalar;                                                                        \
    using Base::RowsAtCompileTime;                                                                      \
    using Base::ColsAtCompileTime;                                                                      \
    using Base::SizeAtCompileTime;                                                                      \
                                                                                                        \
    NAME(void) : NAME_SPACE::Vector<T, N>() {}                                                        \
                                                                                                        \
    template<typename OtherDerived>                                                                     \
    explicit NAME(const Eigen::MatrixBase<OtherDerived>& other) : NAME_SPACE::Vector<T, N>(other) {}  \
                                                                                                        \
    template<typename OtherDerived>                                                                     \
    NAME& operator= (const Eigen::MatrixBase <OtherDerived>& other)                                     \
    {                                                                                                   \
        this->Base::operator=(other);                                                                   \
        return *this;                                                                                   \
    }
#endif

namespace KalmanFilter
{
/**
 * @namespace KalmanFilter
 * @class Matrix
 * @brief Template type for matrices
 * @param T The numeric scalar type
 * @param rows The number of row
 * @param cols The number of column
 */
template<typename T, int rows, int cols>
using Matrix = Eigen::Matrix<T, rows, cols>;

/**
 * @namespace KalmanFilter
 * @class Vector
 * @brief Template type for vectors
 * @param T The numeric scalar type
 * @param N The vector dimension
 */
template<typename T, int N>
class Vector : public Matrix<T, N, 1>
{
public:
  //! Matrix base type
  using Base = Matrix<T, N, 1>;
  using typename Base::Scalar;
  using Base::RowsAtCompileTime;
  using Base::ColsAtCompileTime;
  using Base::SizeAtCompileTime;

  /**
   * @brief Constructor
   */
  Vector() : Matrix<T, N, 1>() {}

  /**
   * @brief Copy constructor
   */
  template<typename OtherDerived>
  explicit Vector(const Eigen::MatrixBase <OtherDerived> &other)
    : Matrix<T, N, 1>(other) {}

  /**
   * @brief Copy assignment constructor
   */
  template<typename OtherDerived>
  Vector &operator=(const Eigen::MatrixBase <OtherDerived> &other)
  {
    this->Base::operator=(other);
    return *this;
  }
};

/**
 * @namespace KalmanFilter
 * @class Cholesky
 * @brief Cholesky square root decomposition of a symmetric positive-definite matrix
 * @param MatrixType The matrix type
 * @param UpLo Square root form (Eigen::Lower or Eigen::Upper)
 */
template<typename MatrixType, int UpLo = Eigen::Lower>
class Cholesky : public Eigen::LLT<MatrixType, UpLo>
{
public:
  Cholesky() : Eigen::LLT<MatrixType, UpLo>() {}

  /**
   * @brief Construct cholesky square root decomposition from matrix
   * @param m The matrix to be decomposed
   */
  explicit Cholesky(const MatrixType &m) : Eigen::LLT<MatrixType, UpLo>(m) {}

  /**
   * @brief Set decomposition to identity
   */
  Cholesky& setIdentity()
  {
    this->m_matrix.setIdentity();
    this->m_isInitialized = true;
    return *this;
  }

  /**
   * @brief Check whether the decomposed matrix is the identity matrix
   */
  bool isIdentity() const
  {
    eigen_assert(this->m_isInitialized && "LLT is not initialized.");
    return this->m_matrix.isIdentity();
  }

  /**
   * @brief Set lower triangular part of the decomposition
   * @param matrix The lower part stored in a full matrix
   */
  template<typename Derived>
  Cholesky& setL(const Eigen::MatrixBase <Derived> &matrix)
  {
    this->m_matrix = matrix.template triangularView<Eigen::Lower>();
    this->m_isInitialized = true;
    return *this;
  }

  /**
   * @brief Set upper triangular part of the decomposition
   * @param matrix The upper part stored in a full matrix
   */
  template<typename Derived>
  Cholesky& setU(const Eigen::MatrixBase <Derived> &matrix)
  {
    this->m_matrix = matrix.template triangularView<Eigen::Upper>().adjoint();
    this->m_isInitialized = true;
    return *this;
  }
};

/**
 * @namespace KalmanFilter
 * @name SquareMatrix
 * @brief Template type representing a square matrix
 * @param T The numeric scalar type
 * @param N The Matrix dimension
 */
template<typename T, int N>
using SquareMatrix = Matrix<T, N, N>;

/**
 * @namespace KalmanFilter
 * @name CovarianceMatrix
 * @brief Template type for covariance matrix
 * @param Type The vector type for which to generate a covariance (usually a state or measurement type)
 */
template<typename Type>
using CovarianceMatrix = SquareMatrix<typename
Type::Scalar,
  Type::RowsAtCompileTime>;

/**
 * @namespace KalmanFilter
 * @name SquareRootCovarianceMatrix
 * @brief Template type for covariance matrix square roots
 * @param Type The vector type for which to generate a covariance (usually a state or measurement type)
 */
template<typename Type>
using SquareRootCovarianceMatrix = Cholesky<CovarianceMatrix<Type>>;

/**
 * @namespace KalmanFilter
 * @class Covariance
 * @brief Abstract base class for covariance
 *
 * @param StateType The vector-type of the system state (usually some type derived from KalmanFilter::Vector)
 */
template<typename StateType>
class Covariance
{
protected:
  //! Covariance Matrix
  CovarianceMatrix<StateType> P;

public:
  /**
   * Get Covariance Matrix
   */
  const CovarianceMatrix<StateType>& getCovariance() const { return P; }

  /**
   * Get Covariance Matrix (as square root)
   */
  SquareRootCovarianceMatrix<StateType>
  getSquareRootCovariance() const
  {
    return SquareRootCovarianceMatrix<StateType>(P);
  }

  /**
   * Set Covariance Matrix
   */
  bool setCovariance(const CovarianceMatrix<StateType>& covariance)
  {
    P = covariance;
    return true;
  }

  /**
   * @brief Set Covariance using Square Root
   *
   * @param cov_squareRoot Lower triangular Matrix representing the covariance
   *                      square root (i.e. P = LLˆT)
   */
  bool setSquareRootCovariance(const CovarianceMatrix<StateType>& cov_squareRoot)
  {
    SquareRootCovarianceMatrix<StateType> S;
    S.setL(cov_squareRoot);
    P = S.reconstructedMatrix();
    return true;
  }
protected:
  Covariance()
  {
    P.setIdentity();
  };
};

/**
 * @namespace KalmanFilter
 * @class SquareRootCovariance
 * @brief Abstract base class for square-root filters and models
 *
 * @param StateType The vector-type of the system state (usually some type derived from Kalman::Vector)
 */
template<typename StateType>
class SquareRootCovariance
{
protected:
  //! Square Root Covariance
  SquareRootCovarianceMatrix<StateType> S;

public:
  /**
   * Get covariance (as square root)
   */
  const SquareRootCovarianceMatrix<StateType>& getSquareRootCovariance() const { return S; }

  /**
   * Get covariance reconstructed from square root
   */
  CovarianceMatrix<StateType> getCovariance() const { return S.reconstructedMatrix(); }

  /**
   * Set Covariance
   */
  bool setCovariance(const CovarianceMatrix<StateType>& covariance)
  {
    S.compute(covariance);
    return (S.info() == Eigen::Success);
  }

  /**
   * @brief Set Covariance using Square Root
   *
   * @param covSquareRoot Lower triangular Matrix representing the covariance
   *                      square root (i.e. P = LLˆT)
   */
  bool setSquareRootCovariance(const CovarianceMatrix<StateType>& cov_square_root)
  {
    S.setL(cov_square_root);
    return true;
  }

protected:
  SquareRootCovariance()
  {
    S.setIdentity();
  };
};

/**
 * @namespace KalmanFilter
 * @class KalmanGain
 * @brief Template type of Kalman Gain
 * @param State The system state type
 * @param Measurement The measurement type
 */
template<typename State, typename Measurement>
using KalmanGain = Matrix<typename
State::Scalar,
  State::RowsAtCompileTime,
  Measurement::RowsAtCompileTime>;

/**
 * @namespace KalmanFilter
 * @class SystemTransform
 * @brief Template type for SystemTransform matrix
 * @param Type The vector type for which to generate a SystemTransform matrices (usually a state or measurement type)
 */
template<typename Type>
using SystemTransform = SquareMatrix<typename
Type::Scalar,
  Type::RowsAtCompileTime>;

/**
 * @namespace KalmanFilter
 * @class MeasurementTransform
 * @brief Template type of MeasurementTransform matrix
 * @param State The system state type
 * @param Measurement The measurement type
 */
template<typename State, typename Measurement>
using MeasurementTransform = Matrix<typename
State::Scalar,
  Measurement::RowsAtCompileTime,
  State::RowsAtCompileTime>;

/**
 * @namespace KalmanFilter
 * @class Jacobian
 * @brief Template type of jacobian of A w.r.t. B
 */
template<typename A, typename B>
using Jacobian = Matrix<typename
A::Scalar,
  A::RowsAtCompileTime,
  B::RowsAtCompileTime>;
}

#endif // KALMAN_FILTER_TYPES_HPP
