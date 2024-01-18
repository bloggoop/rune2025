/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @FilePath: Basic/Matrix.hpp
 * @Description: Define some custom matrices.
 *
 */
#ifndef KALMAN_FILTER_MATRIX_HPP_
#define KALMAN_FILTER_MATRIX_HPP_

#include <cmath>
#include <Eigen/Dense>

/**
 * @brief Quick Definition of Class Basis Functions
 * @param NAME Class name
 * @param T The numeric scalar type
 * @param N The vector dimension
 */
#ifndef KALMAN_VECTOR
#define KALMAN_VECTOR(NAME, T, N)                                                                       \
    using Base = KalmanFilter::Vector<T, N>;                                                            \
    using typename Base::Scalar;                                                                        \
    using Base::RowsAtCompileTime;                                                                      \
    using Base::ColsAtCompileTime;                                                                      \
    using Base::SizeAtCompileTime;                                                                      \
                                                                                                        \
    NAME(void) : KalmanFilter::Vector<T, N>() {}                                                        \
                                                                                                        \
    template<typename OtherDerived>                                                                     \
    explicit NAME(const Eigen::MatrixBase<OtherDerived>& other) : KalmanFilter::Vector<T, N>(other) {}  \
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
 * @class KalmanFilter::Matrix
 * @brief Template type for matrices
 * @param T The numeric scalar type
 * @param rows The number of row
 * @param cols The number of column
 */
template<typename T, int rows, int cols>
using Matrix = Eigen::Matrix<T, rows, cols>;

/**
 * @class KalmanFilter::Vector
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
    explicit Vector(const Eigen::MatrixBase<OtherDerived> &other)
    : Matrix<T, N, 1>(other) {}

    /**
     * @brief Copy assignment constructor
     */
    template<typename OtherDerived>
    Vector &operator=(const Eigen::MatrixBase<OtherDerived> &other)
    {
        this->Base::operator=(other);
        return *this;
    }
};

/**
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
    Cholesky &setIdentity()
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
    Cholesky &setL(const Eigen::MatrixBase<Derived> &matrix)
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
    Cholesky &setU(const Eigen::MatrixBase<Derived> &matrix)
    {
        this->m_matrix = matrix.template triangularView<Eigen::Upper>().adjoint();
        this->m_isInitialized = true;
        return *this;
    }
};

}

#endif //KALMAN_FILTER_MATRIX_HPP_
