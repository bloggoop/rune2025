/*
 * @Author: Zheng Junzhe
 * @Email zjz0@outlook.com
 * @Date: 2024/2/9 18:17
 * @FilePath: CV_Model.hpp
 * @Description:
 *
 */
#ifndef KALMAN_FILTER_CV_MODEL_HPP
#define KALMAN_FILTER_CV_MODEL_HPP

#include "KalmanFilter/LKF/LinearKalmanFilter.hpp"
#include "KalmanFilter/LKF/LinearModel.hpp"

namespace CV_Model
{
  using TimeUnitBase = std::chrono::microseconds;
/**
 * @brief System state vector-type for a 3DOF robot
 *
 * This is a system state for a very simple target that
 * is characterized by its (x,y,z)-Position and (x,y,z)-Velocity.
 *
 * @param T Numeric scalar type
 */
template<typename T>
class State : public KalmanFilter::Vector<T, 6>
{
public:
  KALMAN_VECTOR(KalmanFilter, State, T, 6)

  //! X-position
  static constexpr size_t X            = 0;
  //! X-Velocity
  static constexpr size_t DERIVATIVE_X = 1;
  //! Y-position
  static constexpr size_t Y            = 2;
  //! Y-Velocity
  static constexpr size_t DERIVATIVE_Y = 3;
  //! Z-position
  static constexpr size_t Z            = 4;
  //! Z-Velocity
  static constexpr size_t DERIVATIVE_Z = 5;


  T x()   const { return (*this)[X]; }
  T y()   const { return (*this)[Y]; }
  T z()   const { return (*this)[Z]; }
  T dx()  const { return (*this)[DERIVATIVE_X]; }
  T dy()  const { return (*this)[DERIVATIVE_Y]; }
  T dz()  const { return (*this)[DERIVATIVE_Z]; }

  T &x()  { return (*this)[X]; }
  T &y()  { return (*this)[Y]; }
  T &z()  { return (*this)[Z]; }
  T &dx() { return (*this)[DERIVATIVE_X]; }
  T &dy() { return (*this)[DERIVATIVE_Y]; }
  T &dz() { return (*this)[DERIVATIVE_Z]; }
};

/**
 * @brief System control-input vector-type for a 3DOF target
 *
 * CV models do not have control-input
 *
 * @param T Numeric scalar type
 */
template<typename T>
class Control : public KalmanFilter::Vector<T, 0> {};

/**
 * @brief System model for a 3DOF robot in CV Model
 *
 * This is the system model defining how our robot moves from one
 * time-step to the next, i.e. how the system state evolves over time.
 *
 * @param T Numeric scalar type
 * @param Covariance Class template to determine the covariance representation
 *  (as covariance matrix (StandardCovarianceBase) or as lower-triangular
 *  covariance square root (SquareRootCovariance))
 */
template<typename T, template<class> class CovarianceBase = KalmanFilter::Covariance>
class SystemModel : public KalmanFilter::LinearSystemModel<State<T>, Control<T>, TimeUnitBase, CovarianceBase>
{
public:
  //! State type shortcut definition
  using S = CV_Model::State<T>;

  //! Control type shortcut definition
  using C = CV_Model::Control<T>;

  //! Time Unit
  using TimeUnit = TimeUnitBase;

  struct SystemModelNoise
  {
    T sigma_x;
    T sigma_y;
    T sigma_z;
  };
  explicit SystemModel(const SystemModelNoise & system_model_noise)
  {
    system_model_noise_ = system_model_noise;
  }

  void setNoise(const SystemModelNoise & system_model_noise)
  {
    system_model_noise_ = system_model_noise;
  }

  /**
   * @brief Definition of linear state transition function
   *
   * This function defines how the system state is propagated through time,
   * i.e. it defines in which state \f$\hat{x}_{k+1}\f$ is system is expected to
   * be in time-step \f$k+1\f$ given the current state \f$x_k\f$ in step \f$k\f$ and
   * the system control input \f$u\f$.
   *
   * @param [in] x The system state in current time-step
   * @param [in] u The control vector input
   * @param [in] sampling_time The sampling time
   * @returns The (predicted) system state in the next time-step
   */
  S f(const S& x, [[maybe_unused]] const C& u, const TimeUnit& sampling_time) const override
  {
    return f(x, sampling_time);
  }

  /**
   * @brief Definition of linear state transition function (u = 0)
   *
   * This function defines how the system state is propagated through time,
   * i.e. it defines in which state \f$\hat{x}_{k+1}\f$ is system is expected to
   * be in time-step \f$k+1\f$ given the current state \f$x_k\f$ in step \f$k\f$ and
   * the system control input \f$u\f$.
   *
   * @param [in] x The system state in current time-step
   * @param [in] sampling_time The sampling time
   * @returns The (predicted) system state in the next time-step
   */
  S f(const S& x, const TimeUnit& sampling_time) const
  {
    const T dt = sampling_time.count() / 1e6; // seconds
    //! Predicted state vector after transition
    S x_next;

    x_next.x()  = x.x() + dt * x.dx();
    x_next.y()  = x.y() + dt * x.dy();
    x_next.z()  = x.z() + dt * x.dz();
    x_next.dx() = x.dx();
    x_next.dy() = x.dy();
    x_next.dz() = x.dz();

    // Return transitioned state vector
    return x_next;
  }
protected:
  SystemModel()
  {
    this->F <<
      1, 0, 0, 0, 0, 0,
      0, 1, 0, 0, 0, 0,
      0, 0, 1, 0, 0, 0,
      0, 0, 0, 1, 0, 0,
      0, 0, 0, 0, 1, 0,
      0, 0, 0, 0, 0, 1;

    this->P <<
      1e-3, 0,    0,    0,    0,    0,
      0,    1e-1, 0,    0,    0,    0,
      0,    0,    1e-3, 0,    0,    0,
      0,    0,    0,    1e-1, 0,    0,
      0,    0,    0,    0,    1e-3, 0,
      0,    0,    0,    0,    0,    1e-1;
  }

  void updateTransform(const TimeUnit& sampling_time) override
  {
    const T t = sampling_time.count() / 1e6; // seconds
    this->F <<
      1, t, 0, 0, 0, 0,
      0, 1, 0, 0, 0, 0,
      0, 0, 1, t, 0, 0,
      0, 0, 0, 1, 0, 0,
      0, 0, 0, 0, 1, t,
      0, 0, 0, 0, 0, 1;
  }

  void updateCovariance(const TimeUnit& sampling_time) override
  {
    const T t = sampling_time.count() / 1e6; // seconds
    // clang-format off

    const T t2 = t * t;
    const T t3 = t * t * t;
    const T t4 = t * t * t * t;
    const T sx_2 = system_model_noise_.sigma_x * system_model_noise_.sigma_x;
    const T sy_2 = system_model_noise_.sigma_y * system_model_noise_.sigma_y;
    const T sz_2 = system_model_noise_.sigma_z * system_model_noise_.sigma_z;

    this->P <<
      t4 * sx_2 / 4, t3 * sx_2 / 2, 0,             0,             0,             0,
      t3 * sx_2 / 2, t2 * sx_2,     0,             0,             0,             0,
      0,             0,             t4 * sy_2 / 4, t3 * sy_2 / 2, 0,             0,
      0,             0,             t3 * sy_2 / 2, t2 * sy_2,     0,             0,
      0,             0,             0,             0,             t4 * sz_2 / 4, t3 * sz_2 / 2,
      0,             0,             0,             0,             t3 * sz_2 / 2, t2 * sz_2;
    // clang-format on
  }
private:
  SystemModelNoise system_model_noise_;
};

/**
 * @brief Measurement vector measuring the robot position
 *
 * @param T Numeric scalar type
 */
template<typename T>
class PositionMeasurement : public KalmanFilter::Vector<T, 3>
{
public:
  KALMAN_VECTOR(KalmanFilter, PositionMeasurement, T, 3)

  //! X-position
  static constexpr size_t X = 0;
  //! Y-Position
  static constexpr size_t Y = 1;
  //! Z-Position
  static constexpr size_t Z = 2;

  T x()   const { return (*this)[X]; }

  T y()   const { return (*this)[Y]; }

  T z()   const { return (*this)[Z]; }

  T &x()  { return (*this)[X]; }

  T &y()  { return (*this)[Y]; }

  T &z()  { return (*this)[Z]; }

  KalmanFilter::Vector<T, 3>         camera_frame_position() const { return camera_frame_position_; }
  KalmanFilter::Vector<T, 3>&        camera_frame_position()       { return camera_frame_position_; }
  KalmanFilter::SquareMatrix<T, 3>   rot_camera2odom() const { return rot_camera2odom_; }
  KalmanFilter::SquareMatrix<T, 3> & rot_camera2odom()       { return rot_camera2odom_; }
private:
  // ! Rotation from Camera frame to Odom frame
  KalmanFilter::SquareMatrix<T, 3> rot_camera2odom_ = KalmanFilter::SquareMatrix<T, 3>::Identity();
  // ! Camera target position
  KalmanFilter::Vector<T, 3>       camera_frame_position_;
};


/**
 * @brief Measurement model for measuring the position of the robot
 *        using camera frame position.
 *
 *  The measured values are given by converting the position
 *  in the camera coordinate system to the inertial coordinate system
 *
 * @param T Numeric scalar type
 * @param Covariance Class template to determine the covariance representation
 *  (as covariance matrix (StandardCovarianceBase) or as lower-triangular
 *  covariance square root (SquareRootCovariance))
 */
template<typename T, template<class> class CovarianceBase = KalmanFilter::Covariance>
class PositionMeasurementModel : public KalmanFilter::LinearMeasurementModel<State<T>, PositionMeasurement<T>, CovarianceBase>
{
public:
  //! State type shortcut definition
  using S = CV_Model::State<T>;
  //! Measurement type shortcut definition
  using M = CV_Model::PositionMeasurement<T>;

  struct MeasurementModelNoise
  {
    T sigma_x;
    T sigma_theta;
    T sigma_phi;
  };

  /**
   * @brief Constructor
   */
  explicit PositionMeasurementModel(const MeasurementModelNoise & measurement_model_noise)
  {
    this->H <<
      1, 0, 0, 0, 0, 0,
      0, 0, 1, 0, 0, 0,
      0, 0, 0, 0, 1, 0;

    measurement_model_noise_ = measurement_model_noise;
  }

  void setNoise(const MeasurementModelNoise & measurement_model_noise)
  {
    measurement_model_noise_ = measurement_model_noise;
  }

  /**
   * @brief Definition of measurement function
   *
   * This function maps the system state to the measurement that is expected
   * to be received from the sensor assuming the system is currently in the
   * estimated state.
   *
   * @param [in] x The system state in current time-step
   * @returns The (predicted) sensor measurement for the system state
   */
  M h(const S& x) const override
  {
    M measurement;

    measurement.x() = x.x();
    measurement.y() = x.y();
    measurement.z() = x.z();

    return measurement;
  }
protected:
  void updateCovariance(const M & m) override
  {
    Eigen::Vector3d odom_position{m.x(), m.y(), m.z()};
    Eigen::Matrix3d c2o = m.rot_camera2odom();
    const Eigen::Vector3d c_m = c2o.inverse() * odom_position;
    const T c_x = c_m[0];
    const T c_y = c_m[1];
    const T c_z = c_m[2];
    const T camera_x_2 =  c_x * c_x;
    const T tan_theta  = -c_y / c_x;
    const T tan_phi    =  c_z / c_x;

    const T tan_theta_2 = tan_theta * tan_theta;
    const T tan_phi_2   = tan_phi   * tan_phi;

    const T cos_theta = c_x / std::sqrt( c_y*c_y + c_x*c_x );
    const T cos_phi   = c_x / std::sqrt( c_z*c_z + c_x*c_x );

    const T cos_theta_4 = cos_theta * cos_theta * cos_theta * cos_theta;
    const T cos_phi_4   = cos_phi * cos_phi * cos_phi * cos_phi;

    const auto m_noise = measurement_model_noise_;
    const T sigma_x_2     = m_noise.sigma_x     * m_noise.sigma_x;
    const T sigma_theta_2 = m_noise.sigma_theta * m_noise.sigma_theta;
    const T sigma_phi_2   = m_noise.sigma_phi   * m_noise.sigma_phi;

    const T sigma_1 = -sigma_x_2 * tan_phi* tan_theta;
    const T sigma_2 = -sigma_x_2 * tan_theta;
    const T sigma_3 = sigma_x_2 * tan_phi;
    const T sigma_4 = sigma_x_2 * tan_theta_2 + sigma_theta_2 * camera_x_2 / cos_theta_4;
    const T sigma_5 = sigma_x_2 * tan_phi_2   + sigma_phi_2   * camera_x_2 / cos_phi_4;

    // clang-format off
    KalmanFilter::CovarianceMatrix<M> R_camera;
    R_camera <<
      sigma_x_2, sigma_2,  sigma_3,
      sigma_2,   sigma_4,  sigma_1,
      sigma_3,   sigma_1,  sigma_5;

    const auto C_c2o = m.rot_camera2odom();

    this->P << C_c2o * R_camera * C_c2o.transpose();
  }
private:
  MeasurementModelNoise measurement_model_noise_;
};
}
#endif // KALMAN_FILTER_CV_MODEL_HPP
