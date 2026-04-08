#ifndef TRACKER_NORMALSPINNING_MODEL_PEKF_EKF_PEKF_HPP_
#define TRACKER_NORMALSPINNING_MODEL_PEKF_EKF_PEKF_HPP_

#include <ceres/jet.h>
#include <Eigen/Dense>
namespace rm
{
namespace tracker
{
class EKF_PEKF
{
public:
  static constexpr int N_X = 11;
  // State Vector;
  static constexpr int N_pts = 4;
  //Number of points;
  static constexpr int N_Z = 2 * N_pts;
  //Measurement Vector;
  using MatrixXX = Eigen::Matrix<double, N_X, N_X>;
  using MatrixZX = Eigen::Matrix<double, N_Z, N_X>;
  using MatrixXZ = Eigen::Matrix<double, N_X, N_Z>;
  using MatrixZZ = Eigen::Matrix<double, N_Z, N_Z>;
  using VectorX = Eigen::Matrix<double, N_X, 1>;
  using VectorZ = Eigen::Matrix<double, N_Z, 1>;
  // transition to [-PI, PI] in radian
  template <typename T>
  static inline T std_rad(T angle)
  {
    while (angle > T(M_PI)) 
    {
      angle -= T(2) * T(M_PI);
    }
    while (angle < -T(M_PI)) 
    {
      angle += T(2) * T(M_PI);
    }
    return angle;
  }
  
  struct Predict
  {
    //! X-position
    static constexpr size_t X  = 0;
    //! X-Velocity
    static constexpr size_t dX = 1;
    //! Y-position
    static constexpr size_t Y  = 2;
    //! Y-Velocity
    static constexpr size_t dY = 3;
    //! Z-position
    static constexpr size_t Z = 4;
    //! Z-Velocity
    static constexpr size_t dZ = 5;
    //! Z2 = Z + pZ
    static constexpr size_t pZ = 6;
    //! ALPHA-position
    static constexpr size_t ALPHA  = 7;
    //! ALPHA-Velocity(Armor Yaw)
    static constexpr size_t dALPHA = 8;
    //! R1
    static constexpr size_t R1  = 9;
    //! R2
    static constexpr size_t R2 = 10;

    //! State Transform Func
    template <typename T>
    void operator() (const T x0[N_X],  T x1[N_X])
    {   
        const double dt = sampling_time_;
        x1[Predict::X] = x0[Predict::X] + x0[Predict::dX] * dt;
        x1[Predict::dX] = x0[Predict::dX];
        x1[Predict::Y] = x0[Predict::Y] + x0[Predict::dY] * dt;
        x1[Predict::dY] = x0[Predict::dY];
        x1[Predict::Z] = x0[Predict::Z] + x0[Predict::dZ] * dt;
        x1[Predict::dZ] = x0[Predict::dZ];
        x1[Predict::ALPHA] = x0[Predict::ALPHA] + x0[Predict::dALPHA] * dt;
        x1[Predict::dALPHA] = x0[Predict::dALPHA];
        x1[Predict::pZ] = x0[Predict::pZ];
        x1[Predict::R1] = x0[Predict::R1];
        x1[Predict::R2] = x0[Predict::R2];
    }
    //TODO: Remember need undistort points;
    double sampling_time_; // Unit: Seconds

    explicit Predict(double sampling_time)
    : sampling_time_(sampling_time) {}
  };

  struct Measure
  {
    //! Point1
    static constexpr size_t u1 = 0;
    static constexpr size_t v1 = 1;
    //! Point2
    static constexpr size_t u2 = 2;
    static constexpr size_t v2 = 3;
    //! Point3
    static constexpr size_t u3 = 4;
    static constexpr size_t v3 = 5;
    //! Point4
    static constexpr size_t u4 = 6;
    static constexpr size_t v4 = 7; 

    int pair_id_;
    int armor_id_;

    Eigen::Matrix3d camera_K_;
    Eigen::Matrix<double, 4, 3> armor_points_;
    Eigen::Vector<double, 5> distort_coefficient_;
    Eigen::Matrix3d camera2odom_rotation_;
    Eigen::Matrix3d camera2odom_rotation_inverse_;
    Eigen::Vector3d camera2odom_translation_;

    double pitch_ = 15 / 180 * M_PI;

    explicit Measure(int armor_id,  Eigen::Matrix3d &camera_K,
                     Eigen::Matrix<double, 4, 3> &armor_points,
                     Eigen::Vector<double, 5> &distorted_coefficient, 
                     Eigen::Matrix3d &camera2odom_rotation, 
                     Eigen::Vector3d &camera2odom_translation)
                     : armor_id_(armor_id), camera_K_(camera_K),
                     armor_points_(armor_points), distort_coefficient_(distorted_coefficient),
                     camera2odom_rotation_(camera2odom_rotation),
                     camera2odom_translation_(camera2odom_translation)
    {
        if (armor_id < 0 || armor_id > 3)
        {
            throw std::out_of_range("Measure Pair ID out of range. ");
        }
        armor_id_ = armor_id;
        pair_id_ = armor_id % 2;

        camera2odom_rotation_ = camera2odom_rotation;
        camera2odom_rotation_inverse_ = camera2odom_rotation.inverse();
        camera2odom_translation_ = camera2odom_translation;

    }

    //! Measure Transform Func
    template <typename T>
    void operator() (const T x0[N_X], T z0[N_Z])
    {
        Eigen::Matrix<T, 3, 3> rep103_2_opencv;
        Eigen::Matrix<T, 3, 3> Rotation_unit_armor;
        Eigen::Matrix<T, 3, 3> Rotation_odom_unit;
        Eigen::Matrix<T, 3, 1> Translation_unit_armor;
        Eigen::Matrix<T, 3, 1> Translation_odom_unit;

        T R = (pair_id_) ? x0[Predict::R1] : x0[Predict::R2];
        T armor_pz = (pair_id_) ? T(0) : x0[Predict::pZ];
        T total_yaw = std_rad(x0[Predict::ALPHA] + T(armor_id_) * T(M_PI_2));
        
        T sin_total_yaw = ceres::sin(total_yaw);
        T cos_total_yaw = ceres::cos(total_yaw);

        T sin_pitch = T(std::sin(pitch_));
        T cos_pitch = T(std::cos(pitch_));

        rep103_2_opencv <<
        T(0),   T(-1),  T(0),
        T(0),   T(0),   T(-1),
        T(1),   T(0),   T(0);

        Rotation_unit_armor <<
          cos_pitch,       T(0), sin_pitch,
               T(0),       T(1),      T(0),
         -sin_pitch,       T(0), cos_pitch;

        Rotation_odom_unit <<
          cos_total_yaw, -sin_total_yaw, T(0),
          sin_total_yaw,  cos_total_yaw, T(0),
                   T(0),           T(0), T(1);

        Translation_unit_armor <<
          -R, T(0), armor_pz;

        Translation_odom_unit <<
        x0[Predict::X], x0[Predict::Y], x0[Predict::Z];
        
        Eigen::Matrix<T, 3, 3> camera_K_T = camera_K_.cast<T>();
        Eigen::Matrix<T, 3, 3> camera2odom_rotation_inverse_T = camera2odom_rotation_inverse_.cast<T>();
        Eigen::Matrix<T, 3, 1> camera2odom_translation_T = camera2odom_translation_.cast<T>();
        Eigen::Matrix<T, 4, 3> armor_points_T = armor_points_.cast<T>();

        for (int i = 0; i < 4; ++ i)
        {
          Eigen::Matrix<T, 3, 1> armor_point = armor_points_T.row(i).transpose();
          Eigen::Matrix<T, 3, 1> unit_point = Rotation_unit_armor * armor_point + Translation_unit_armor;

          Eigen::Matrix<T, 3, 1> odom_point = Rotation_odom_unit * unit_point + Translation_odom_unit;
          Eigen::Matrix<T, 3, 1> camera_point = camera2odom_rotation_inverse_T * (odom_point - camera2odom_translation_T);
          Eigen::Matrix<T, 3, 1> CV_point = rep103_2_opencv * camera_point;
          
          T Zpoint = CV_point.z();
          Eigen::Matrix<T, 3, 1> image_points = camera_K_T * (CV_point / Zpoint);
          z0[2 * i] = image_points.x();
          z0[2 * i + 1] = image_points.y();
        }
    
    }

  };

  struct StateNoise
  {
    double sigmaSquare_x;
    double sigmaSquare_y;
    double sigmaSquare_z;
    double sigmaSquare_pz;
    double sigmaSquare_alpha;
    double sigmaSquare_r;
  };

  struct MeasureNoise
  {
    double k_base;
    double k_distance;
    double k_angle;

    double k_x;
    double k_y;
    double k_theta;
    double k_height;
    double k;
  };

  private:
    double ChiSquare_thereshold_{};
    size_t ChiSquare_err_count_{};
    size_t not_normal_count_{};
    StateNoise state_noise_{};
    MeasureNoise measure_noise_{};
    VectorX  Xe_    = VectorX::Zero();      // X_estimate
    VectorX  Xp_    = VectorX::Zero();      // X_predict
    MatrixXX F_     = MatrixXX::Identity(); // Predict_Jacobian
    MatrixZX H_     = MatrixZX::Zero();     // Measurement_Jacobian
    MatrixXX P_     = MatrixXX::Identity(); // State_Covariance
    MatrixXX Pinit_ = MatrixXX::Identity(); // Init_State_Covariance
    MatrixXX Q_     = MatrixXX::Identity(); // Predict_Process_Covariance
    MatrixZZ R_     = MatrixZZ::Identity(); // Measurement_Process_Covariance
    VectorZ errZ_ = VectorZ::Zero();
    std::vector<MatrixZZ> Rs_;              // Measurement_Process_Covariances
    MatrixXZ K_     = MatrixXZ::Zero();     // Kalman_Gain
    VectorZ  Zp_    = VectorZ::Zero();      // Z_predict
    Eigen::Matrix3d camera_K_;
    Eigen::Vector<double, 5> distort_coefficient_;
    Eigen::Matrix<double, 4, 3> armor_points_;
    Eigen::Matrix3d camera2odom_rotation_;
    Eigen::Vector3d camera2odom_translation_;
public:
  VectorZ getErrZ() const
  {
    return errZ_;
  }
//TODO: Need to change the way of transmitting variabes;
  EKF_PEKF(double ChiSquare_threshold, const VectorX &X_init = VectorX::Zero())
  : ChiSquare_thereshold_(ChiSquare_threshold), Xe_(X_init)
  { 
    //X      dX     Y      dY     Z       dZ      pZ      ALPHA dALPHA R1     R2
    Pinit_ <<
      0.001, 0,     0,     0,     0,      0,      0,      0,    0,    0,      0,
      0,     0.001, 0,     0,     0,      0,      0,      0,    0,    0,      0,
      0,     0,     0.001, 0,     0,      0,      0,      0,    0,    0,      0,
      0,     0,     0,     0.001, 0,      0,      0,      0,    0,    0,      0,
      0,     0,     0,     0,     0.0001, 0,      0,      0,    0,    0,      0,
      0,     0,     0,     0,     0,      0.0001, 0,      0,    0,    0,      0,
      0,     0,     0,     0,     0,      0,      0.0001, 0,    0,    0,      0,
      0,     0,     0,     0,     0,      0,      0,      0.01, 0,    0,      0,
      0,     0,     0,     0,     0,      0,      0,      0,    0.01, 0,      0,
      0,     0,     0,     0,     0,      0,      0,      0,    0,    0.0003, 0,
      0,     0,     0,     0,     0,      0,      0,      0,    0,    0,      0.0003;
    P_ = Pinit_;
    std::ranges::for_each(Rs_, [this](auto &R) { R = R_; });
  }
  ~EKF_PEKF() = default;

  size_t ChiSquare_err_count() const { return ChiSquare_err_count_; }
  size_t not_normal_count() const {  return not_normal_count_;}
  VectorX Xe() const { return Xe_; }
  VectorX Xp() const { return Xp_; }

  bool isnormal()
  {
    if (!Xe_.array().isFinite().all()) return false;
    if (!Xp_.array().isFinite().all()) return false;
    if (!Zp_.array().isFinite().all()) return false;
    if (!F_.array().isFinite().all()) return false;
    if (!H_.array().isFinite().all()) return false;
    if (!P_.array().isFinite().all()) return false;
    if (!Q_.array().isFinite().all()) return false;
    if (!R_.array().isFinite().all()) return false;
    if (!K_.array().isFinite().all()) return false;
    return true;
  }

  void updateExtrinsics(const Eigen::Matrix3d& R_c2o, const Eigen::Vector3d& t_c2o) 
  {
    camera2odom_rotation_ = R_c2o;
    camera2odom_translation_ = t_c2o;
  }

  void reset()
  {
    Xe_.setZero();
    Xp_.setZero();
    F_ = MatrixXX::Identity();
    H_.setZero();
    P_ = Pinit_;
    Q_ = MatrixXX::Identity();
    R_ = MatrixZZ::Identity();
    K_.setZero();
    Zp_.setZero();
  }

  MatrixXX updateQ(double sampling_time, StateNoise state_noise)
  {
    const auto& dt = sampling_time;
    const double t2 = dt * dt;
    const double t3 = dt * dt * dt;

    const auto& [sx_2, sy_2, sz_2, spz_2, salpha_2, sr_2] = state_noise;
    Q_ <<
    t3*sx_2/3, t2*sx_2/2, 0,         0,         0,         0,         0,        0,             0,             0,       0,
    t2*sx_2/2, dt*sx_2,   0,         0,         0,         0,         0,        0,             0,             0,       0,
    0,         0,         t3*sy_2/3, t2*sy_2/2, 0,         0,         0,        0,             0,             0,       0,
    0,         0,         t2*sy_2/2, dt*sy_2,   0,         0,         0,        0,             0,             0,       0,
    0,         0,         0,         0,         t3*sz_2/3, t2*sz_2/2, 0,        0,             0,             0,       0,
    0,         0,         0,         0,         t2*sz_2/2, dt*sz_2,   0,        0,             0,             0,       0,
    0,         0,         0,         0,         0,         0,         spz_2*dt, 0,             0,             0,       0,
    0,         0,         0,         0,         0,         0,         0,        t3*salpha_2/3, t2*salpha_2/2, 0,       0,
    0,         0,         0,         0,         0,         0,         0,        t2*salpha_2/2, dt*salpha_2,   0,       0,
    0,         0,         0,         0,         0,         0,         0,        0,             0,             sr_2*dt, 0,
    0,         0,         0,         0,         0,         0,         0,        0,             0,             0,       sr_2*dt;

    return Q_;
  }

  template<typename TransformFunc>
  VectorX predict(TransformFunc &&func)
  {
    ceres::Jet<double, N_X> Xe_auto_jet[N_X];
    for (int i = 0; i < N_X; i++)
    {
      Xe_auto_jet[i].a = Xe_[i];
      Xe_auto_jet[i].v[i] = 1;
    }
    ceres::Jet<double, N_X> Xp_auto_jet[N_X];
    func(Xe_auto_jet, Xp_auto_jet);
    for (int i = 0; i < N_X; i++)
    {
      Xp_[i] = Xp_auto_jet[i].a;
      F_.block(i, 0, 1, N_X) = Xp_auto_jet[i].v.transpose();
    }
    P_ = F_ * P_ * F_.transpose() + Q_;
    return Xp_;
  }

  
  MatrixZZ updateR(MeasureNoise measure_noise, autoaim_sys_interfaces::msg::RotatedRect &left_lightbar, autoaim_sys_interfaces::msg::RotatedRect &right_lightbar)
  {
    const auto& [k_base, k_distance, k_angle, sigma_x, sigma_y, sigma_theta, sigma_h, sigma_k] = measure_noise;

    const double left_lightbar_x = left_lightbar.center_x;
    const double left_lightbar_y = left_lightbar.center_y;
    const double left_lightbar_theta = left_lightbar.angle;
    const double left_lightbar_h = left_lightbar.height;
    const double left_lightbar_w = left_lightbar.width;

    const double right_lightbar_x = right_lightbar.center_x;
    const double right_lightbar_y = right_lightbar.center_y;
    const double right_lightbar_theta = right_lightbar.angle;
    const double right_lightbar_h = right_lightbar.height;  
    const double right_lightbar_w = right_lightbar.width;

    const double cos_theta_l = std::cos(left_lightbar_theta);
    const double sin_theta_l = std::sin(left_lightbar_theta);
    const double cos_theta_r = std::cos(right_lightbar_theta);
    const double sin_theta_r = std::sin(right_lightbar_theta);
    const double cos_theta_l_2 = cos_theta_l * cos_theta_l;
    const double sin_theta_l_2 = sin_theta_l * sin_theta_l;
    const double cos_theta_r_2 = cos_theta_r * cos_theta_r;
    const double sin_theta_r_2 = sin_theta_r * sin_theta_r;

    const double area_l_inverse = 1.0 / (left_lightbar_h * left_lightbar_w);
    const double area_r_inverse = 1.0 / (right_lightbar_h * right_lightbar_w);
    
    const double h_l_2 = left_lightbar_h * left_lightbar_h;
    const double h_r_2 = right_lightbar_h * right_lightbar_h;
    const double sigma_theta_2 = sigma_theta * sigma_theta;
    const double sigma_h_2 = sigma_h * sigma_h;
    const double sigma_x_2 = sigma_x * sigma_x;
    const double sigma_y_2 = sigma_y * sigma_y;

    const double sigma_1 = h_l_2 * (sigma_theta_2 + sigma_k * area_l_inverse)  * 0.25;
    const double sigma_2 = (sigma_h_2 + sigma_k * area_l_inverse)  * 0.25;
    const double sigma_3 = sigma_k * area_l_inverse;

    const double sigma_4 = h_r_2 * (sigma_theta_2 + sigma_k * area_r_inverse)  * 0.25;
    const double sigma_5 = (sigma_h_2 + sigma_k * area_r_inverse)  * 0.25;
    const double sigma_6 = sigma_k * area_r_inverse;

    const double R00 = sigma_1 * cos_theta_l_2 + sigma_x_2 + sigma_2 * sin_theta_l_2 + sigma_3;
    const double R01 = (sigma_1 - sigma_2) * sin_theta_l * cos_theta_l;
    const double R06 = -sigma_1 * cos_theta_l_2 + sigma_x_2 - sigma_2 * sin_theta_l_2 + sigma_3;
    const double R07 = -sigma_1 * sin_theta_l * cos_theta_l + sigma_2 * sin_theta_l * cos_theta_l;
    const double R10 = sigma_1 * sin_theta_l * cos_theta_l - sigma_2 * sin_theta_l * cos_theta_l;
    const double R11 = sigma_1 * sin_theta_l_2 + sigma_y_2 + sigma_2 * cos_theta_l_2 + sigma_3;
    const double R16 = -sigma_1 * sin_theta_l * cos_theta_l + sigma_2 * sin_theta_l * cos_theta_l;
    const double R17 = -sigma_1 * sin_theta_l_2 + sigma_y_2 - sigma_2 * cos_theta_l_2 + sigma_3;
    const double R60 = -sigma_1 * cos_theta_l_2 + sigma_x_2 - sigma_2 * sin_theta_l_2 + sigma_3;
    const double R61 = -sigma_1 * sin_theta_l * cos_theta_l + sigma_2 * sin_theta_l * cos_theta_l;
    const double R66 = sigma_1 * cos_theta_l_2 + sigma_x_2 + sigma_2 * sin_theta_l_2 + sigma_3;
    const double R67 = sigma_1 * sin_theta_l * cos_theta_l - sigma_2 * sin_theta_l * cos_theta_l;
    const double R70 = -sigma_1 * sin_theta_l * cos_theta_l + sigma_2 * sin_theta_l * cos_theta_l;
    const double R71 = -sigma_1 * sin_theta_l_2 + sigma_y_2 - sigma_2 * cos_theta_l_2 + sigma_3;
    const double R76 = sigma_1 * sin_theta_l * cos_theta_l - sigma_2 * sin_theta_l * cos_theta_l;
    const double R77 = sigma_1 * sin_theta_l_2 + sigma_y_2 + sigma_2 * cos_theta_l_2 + sigma_3;

    const double R22 = sigma_4 * cos_theta_r_2 + sigma_x_2 + sigma_5 * sin_theta_r_2 + sigma_6;
    const double R23 = (sigma_4 - sigma_5) * sin_theta_r * cos_theta_r;
    const double R24 = -sigma_4 * cos_theta_r_2 + sigma_x_2 - sigma_5 * sin_theta_r_2 + sigma_6;
    const double R25 = -sigma_4 * sin_theta_r * cos_theta_r + sigma_5 * sin_theta_r * cos_theta_r;
    const double R32 = sigma_4 * sin_theta_r * cos_theta_r - sigma_5 * sin_theta_r * cos_theta_r;
    const double R33 = sigma_4 * sin_theta_r_2 + sigma_y_2 + sigma_5 * cos_theta_r_2 + sigma_6;
    const double R34 = -sigma_4 * sin_theta_r * cos_theta_r + sigma_5 * sin_theta_r * cos_theta_r;
    const double R35 = -sigma_4 * sin_theta_r_2 + sigma_y_2 - sigma_5 * cos_theta_r_2 + sigma_6;
    const double R42 = -sigma_4 * cos_theta_r_2 + sigma_x_2 - sigma_5 * sin_theta_r_2 + sigma_6;
    const double R43 = -sigma_4 * sin_theta_r * cos_theta_r + sigma_5 * sin_theta_r * cos_theta_r;
    const double R44 = sigma_4 * cos_theta_r_2 + sigma_x_2 + sigma_5 * sin_theta_r_2 + sigma_6;
    const double R45 = (sigma_4 - sigma_5) * sin_theta_r * cos_theta_r;
    const double R52 = -sigma_4 * sin_theta_r * cos_theta_r + sigma_5 * sin_theta_r * cos_theta_r;
    const double R53 = -sigma_4 * sin_theta_r_2 + sigma_y_2 - sigma_5 * cos_theta_r_2 + sigma_6;
    const double R54 = (sigma_4 - sigma_5) * sin_theta_r * cos_theta_r;
    const double R55 = sigma_4 * sin_theta_r_2 + sigma_y_2 + sigma_5 * cos_theta_r_2 + sigma_6;


    // MatrixZZ image_R_I = MatrixZZ::Identity();
    // MatrixZZ image_R = k_base * k_base * image_R_I;

    R_ <<
        R00, R01, 0,   0,   0,   0,   R06, R07,
        R10, R11, 0,   0,   0,   0,   R16, R17,
        0,   0,   R22, R23, R24, R25, 0,   0,
        0,   0,   R32, R33, R34, R35, 0,   0,
        0,   0,   R42, R43, R44, R45, 0,   0,
        0,   0,   R52, R53, R54, R55, 0,   0,
        R60, R61, 0,   0,   0,   0,   R66, R67,
        R70, R71, 0,   0,   0,   0,   R76, R77;

    return R_;
  }

  // std::vector<MatrixZZ> updateRs(std::vector<Eigen::Matrix<double, 4, 2>> image_points, Eigen::Quaterniond camera2odom_q, MeasureNoise measure_noise)
  // {
  //   const auto& [k_base, k_distance, k_angle, k_x, k_y, k_theta, k_height, k] = measure_noise;
  //   Rs_.clear();
  //   std::vector<MatrixZZ> image_R_s;
  //   for (const auto& image_point : image_points)
  //   {
  //     MatrixZZ image_R_I = MatrixZZ::Identity();
  //     MatrixZZ image_R = k_base * image_R_I;
  //     image_R_s.emplace_back(image_R);
  //   }
  //   Rs_ = image_R_s;
  //   return Rs_;
  // }

  template<class TransformFunc>
  VectorX update(TransformFunc &&func, const VectorZ &Z)
  {

    VectorZ after_process_Z;
    after_process_Z <<
      Z[Measure::u1],
      Z[Measure::v1],
      Z[Measure::u2],
      Z[Measure::v2],
      Z[Measure::u3],
      Z[Measure::v3],
      Z[Measure::u4],
      Z[Measure::v4];
    // Adaptive Get Jacobian H and Zp
    {
      ceres::Jet<double, N_X> Xp_auto_jet[N_X];
      for (int i = 0; i < N_X; i++)
      {
        Xp_auto_jet[i].a = Xp_[i];
        Xp_auto_jet[i].v[i] = 1;
      }
      
      ceres::Jet<double, N_X> Zp_auto_jet[N_Z];
      func(Xp_auto_jet, Zp_auto_jet);
      for (int i = 0; i < N_Z; i++)
      {
        Zp_[i] = Zp_auto_jet[i].a;
        H_.block(i, 0, 1, N_X) = Zp_auto_jet[i].v.transpose();
      }
    }

    K_ = P_ * H_.transpose() * (H_ * P_ * H_.transpose() + R_).inverse();

    EKF_PEKF::VectorZ errZ = after_process_Z - Zp_;
    errZ_ = errZ;
    VectorX delta_Xe = K_ * errZ;
    VectorX Xe_step = Xp_ + delta_Xe;

    double step = 1.0;
    Eigen::Vector3d position_odom = Eigen::Vector3d(Xe_step[Predict::X], Xe_step[Predict::Y], Xe_step[Predict::Z]);
    Eigen::Vector3d position_camera = camera2odom_rotation_.transpose() * (position_odom - camera2odom_translation_);


    // const double SAFE_X_MIN = 0.8;
    // if (position_camera[0] < SAFE_X_MIN)
    // {
    //   Eigen::Vector3d position_xp_odom = Eigen::Vector3d(Xp_[Predict::X], Xp_[Predict::Y], Xp_[Predict::Z]);
    //   Eigen::Vector3d position_xp_camera = camera2odom_rotation_.transpose() * (position_xp_odom - camera2odom_translation_);
    //   // std::clog << "after_process_Z " << after_process_Z.transpose() << std::endl;
    //   // std::clog << "errZ " << errZ.transpose() << std::endl;
    //   // std::clog << "Zp_ " << Zp_.transpose() << std::endl;
    //   // std::clog << "camera_position: " << position_camera[0] << " " << position_camera[1] << " " << position_camera[2] << std::endl;
    //   // std::clog << "P_" << P_ << "K" << K_ <<std::endl;
    //   // std::clog << "delta_Xe" << delta_Xe << std::endl;


    //   if (position_xp_camera[0] > SAFE_X_MIN)
    //   {
    //     double ratio = (SAFE_X_MIN - position_xp_camera[0]) / (position_camera[0] - position_xp_camera[0]);
    //     step = 1.0 - ratio;
    //     step = std::clamp(step, 0.0, 1.0);
    //     // std::clog << "EKF step adjusted: " << step << std::endl;
    //   }
    //   else
    //   {
    //     step = 0.0;
    //     // std::clog << "EKF step adjusted to zero." << std::endl;
    //   }
    // }

    // # I_minus_KH = I - K @ getZ_Hs
    // # P_est = I_minus_KH @ P_hat @ I_minus_KH.T + K @ R2 @ K.T
    Xe_ = Xp_ + step * delta_Xe;
    auto I_minus_KH = MatrixXX::Identity() - K_ * H_;
    P_ = I_minus_KH * P_ * I_minus_KH.transpose() + K_ * R_ * K_.transpose();
   
    // P_ = (MatrixXX::Identity() - K_ * H_) * P_;

    // if (step < 1.0)
    // {
    //   P_ = P_ * 1.1;
    // }

    if (!isnormal())
    {
      reset();
      ++not_normal_count_;
    }
    return Xe_;
  }

  int findBestArmorId(const VectorZ &Z, Eigen::Matrix3d& camera_K,
                      Eigen::Matrix<double, 4, 3>& armor_points,
                      Eigen::Vector<double, 5>& distort_coefficient,
                      Eigen::Matrix3d& camera2odom_rotation,
                      Eigen::Vector3d& camera2odom_translation)
  {
    int best_armor_id = 0;
    std::vector<int> possible_armor_ids = {0, 1, 2, 3};
    double min_chi_square = std::numeric_limits<double>::max();
    
    for (int possible_armor_id : possible_armor_ids)
    {
      ceres::Jet<double, N_X> Xp_auto_jet[N_X];
      for (int i = 0; i < N_X; i++)
      {
        Xp_auto_jet[i].a = Xp_[i];
        Xp_auto_jet[i].v[i] = 1;
      }

      ceres::Jet<double, N_X> Zp_auto_jet[N_Z];

      EKF_PEKF::Measure measure(
        possible_armor_id, 
        camera_K,
        armor_points,
        distort_coefficient,
        camera2odom_rotation,
        camera2odom_translation
      );
      measure(Xp_auto_jet, Zp_auto_jet);

      VectorZ Zp_tmp;
      MatrixZX Hp_tmp;

      for(int i = 0; i < N_Z; i++)
      {
        Zp_tmp[i] = Zp_auto_jet[i].a;
        Hp_tmp.block(i, 0, 1, N_X) = Zp_auto_jet[i].v.transpose(); 
      }
      VectorZ err_Z;
      // err_Z[Measure::u1] = Z[Measure::u1] - Zp_tmp[Measure::u1];
      // err_Z[Measure::v1] = Z[Measure::v1] - Zp_tmp[Measure::v1];
      // err_Z[Measure::u2] = Z[Measure::u2] - Zp_tmp[Measure::u2];
      // err_Z[Measure::v2] = Z[Measure::v2] - Zp_tmp[Measure::v2];
      // err_Z[Measure::u3] = Z[Measure::u3] - Zp_tmp[Measure::u3];
      // err_Z[Measure::v3] = Z[Measure::v3] - Zp_tmp[Measure::v3];
      // err_Z[Measure::u4] = Z[Measure::u4] - Zp_tmp[Measure::u4];
      // err_Z[Measure::v4] = Z[Measure::v4] - Zp_tmp[Measure::v4];
      
      err_Z = Z - Zp_tmp;
      // double pixel_weight = 1.0;

      // VectorZ err_Z_weighted;
      // err_Z_weighted[Measure::u1] = err_Z[Measure::u1] * pixel_weight;
      // err_Z_weighted[Measure::v1] = err_Z[Measure::v1] * pixel_weight;
      // err_Z_weighted[Measure::u2] = err_Z[Measure::u2] * pixel_weight;
      // err_Z_weighted[Measure::v2] = err_Z[Measure::v2] * pixel_weight;
      // err_Z_weighted[Measure::u3] = err_Z[Measure::u3] * pixel_weight;
      // err_Z_weighted[Measure::v3] = err_Z[Measure::v3] * pixel_weight;
      // err_Z_weighted[Measure::u4] = err_Z[Measure::u4] * pixel_weight;
      // err_Z_weighted[Measure::v4] = err_Z[Measure::v4] * pixel_weight;

      MatrixZZ D = Hp_tmp * P_ * Hp_tmp.transpose() + R_;
      double chi_square = err_Z.transpose() * D.inverse() * err_Z;
      //debug
      // last_chi_square[possible_armor_id] = chi_square;

      if (chi_square < min_chi_square)
      {
        min_chi_square = chi_square;
        best_armor_id = possible_armor_id;
      }
      //debug
      // Zp_debug[possible_armor_id] = Zp_tmp;
    }

    return best_armor_id;
  }

  template<class TransformFunc>
  VectorX update(TransformFunc &&func, const VectorZ &Z, int pair_id)
  {
    // Preprocess Measure
    VectorZ after_process_Z;
    after_process_Z <<
      Z[Measure::u1],
      Z[Measure::v1],
      Z[Measure::u2],
      Z[Measure::v2],
      Z[Measure::u3],
      Z[Measure::v3],
      Z[Measure::u4],
      Z[Measure::v4];
    // Adaptive Get Jacobian H and Zp
    {
      ceres::Jet<double, N_X> Xp_auto_jet[N_X];
      for (int i = 0; i < N_X; i++)
      {
        Xp_auto_jet[i].a = Xp_[i];
        Xp_auto_jet[i].v[i] = 1;
      }
      
      ceres::Jet<double, N_X> Zp_auto_jet[N_Z];
      func(Xp_auto_jet, Zp_auto_jet);
      for (int i = 0; i < N_Z; i++)
      {
        Zp_[i] = Zp_auto_jet[i].a;
        H_.block(i, 0, 1, N_X) = Zp_auto_jet[i].v.transpose();
      }
    }

    K_ = P_ * H_.transpose() * (H_ * P_ * H_.transpose() + R_).inverse();

    EKF_PEKF::VectorZ errZ = after_process_Z - Zp_;

    Xe_ = Xp_ + K_ * (errZ);
    P_ = (MatrixXX::Identity() - K_ * H_) * P_;

    if (!isnormal())
    {
      reset();
      ++not_normal_count_;
    }
    return Xe_;
  }

  double ChiSquareTest(const VectorZ& errZ)
  {
    const auto D = H_ * P_ * H_.transpose() + R_;
    return errZ.transpose() * D.inverse() * errZ;
  }

  double ChiSquareTest(const VectorZ& errZ, const MatrixZZ& R)
  {
    const auto D = H_ * P_ * H_.transpose() + R;
    return errZ.transpose() * D.inverse() * errZ;
  }
};

using EKF_PEKFSharePtr = std::shared_ptr<EKF_PEKF>;
}//namespace tracker
}//namespace rm

#endif // TRACKER_NORMALSPINNING_MODEL_PEKF_EKF_PEKF_HPP_
