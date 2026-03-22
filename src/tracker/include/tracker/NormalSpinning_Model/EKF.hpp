#ifndef TRACKER_NORMAL_SPINNING_MODEL_LKF_HPP_
#define TRACKER_NORMAL_SPINNING_MODEL_LKF_HPP_

#include <ceres/jet.h>
#include <Eigen/Dense>

namespace rm
{
namespace tracker
{
class EKF
{
public:
  static constexpr int N_X = 11; // State Vector
  static constexpr int N_Z = 4; // Measurement Vector
  static constexpr int N_CHISQURE = 2; // ChiSqureTest Vector
  using MatrixXX = Eigen::Matrix<double, N_X, N_X>;
  using MatrixZX = Eigen::Matrix<double, N_Z, N_X>;
  using MatrixXZ = Eigen::Matrix<double, N_X, N_Z>;
  using MatrixZZ = Eigen::Matrix<double, N_Z, N_Z>;
  using VectorX = Eigen::Matrix<double, N_X, 1>;
  using VectorZ = Eigen::Matrix<double, N_Z, 1>;
  using ChiSqureVectorZ = Eigen::Matrix<double, N_CHISQURE, 1>;
  using ChiSqureJacobi = Eigen::Matrix<double, N_CHISQURE, N_X>;
  double last_chi_square[4];
  double Zp_debug[4];
  int Xp_alpha_debug;
  // 转换为[-PI,PI] 　单位:弧度制
  template <typename T>
  static inline T std_rad(T angle)
{
    while (angle > T(M_PI)) angle -= T(2) * T(M_PI);
    while (angle <= -T(M_PI)) angle += T(2) * T(M_PI);
    return angle;
}


  static inline double matchAlpha(double source, double target)
  {
    if (std::abs(std_rad(source - target)) < M_PI/4.0)
    {
      return source;
    }
    if (std::abs(std_rad(source + M_PI/2 - target)) < M_PI/4.0)
    {
      return source + M_PI/2.0;
    }
    if (std::abs(std_rad(source + M_PI - target)) < M_PI/4.0)
    {
      return source + M_PI;
    }
    return source - M_PI/2.0;
  }
  static inline double matchAlpha(double source, double target, int pair_id)
  { 
    if (pair_id == 0)
    {
      if (std::abs(std_rad(source - target)) < M_PI/2.0)
      {
        return source;
      }

      return source + M_PI;
    }
    else
    {
      if (std::abs(std_rad(source + M_PI/2 - target)) < M_PI/2.0)
      {
        return source + M_PI/2.0;
      }

      return source - M_PI/2.0;
    }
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
    void operator() (const T x0[N_X], T x1[N_X])
    {
      const double dt = sampling_time_;
      x1[Predict::X]  = x0[Predict::X] + x0[Predict::dX] * dt;
      x1[Predict::dX] = x0[Predict::dX];
      x1[Predict::Y]  = x0[Predict::Y] + x0[Predict::dY] * dt;
      x1[Predict::dY] = x0[Predict::dY];
      x1[Predict::Z]  = x0[Predict::Z] + x0[Predict::dZ] * dt;
      x1[Predict::dZ] = x0[Predict::dZ];
      x1[Predict::pZ] = x0[Predict::pZ];
      x1[Predict::ALPHA]  = x0[Predict::ALPHA] + x0[Predict::dALPHA] * dt;
      x1[Predict::dALPHA] = x0[Predict::dALPHA];
      x1[Predict::R1] = x0[Predict::R1];
      x1[Predict::R2] = x0[Predict::R2];
    }

    double sampling_time_; // Unit: Second

    explicit Predict(double sampling_time)
    : sampling_time_(sampling_time) {}
  };

  struct Measure
  {
    //! X-position
    static constexpr size_t X = 0;
    //! Y-Position
    static constexpr size_t Y = 1;
    //! Z-Position
    static constexpr size_t Z = 2;
    //! ALPHA-Position
    static constexpr size_t ALPHA = 3;

    
    
    //! Measure Transform Func
    template <typename T>
    void operator() (const T x0[N_X], T z0[N_Z])
    { 
    
      T R = (pair_id_) ? x0[Predict::R2] : x0[Predict::R1];
      T Z = (pair_id_) ? x0[Predict::Z] +  x0[Predict::pZ] : x0[Predict::Z];
    
      T armor_angle = x0[Predict::ALPHA] + T(armor_id_) * T(M_PI_2);
    
      z0[Measure::X] = x0[Predict::X] - ceres::cos(armor_angle) * R;
      z0[Measure::Y] = x0[Predict::Y] - ceres::sin(armor_angle) * R;
      z0[Measure::Z] = Z;
      z0[Measure::ALPHA] = std_rad(armor_angle);
    }

    int pair_id_;
    int armor_id_;

    explicit Measure(int armor_id)
    {
      if (armor_id < 0 || armor_id > 3)
      {
        throw std::out_of_range("Measure Pair ID out of range.");
      }
      armor_id_ = armor_id;
      pair_id_ = armor_id % 2;
      
    }
  };

  // struct ChiSqureTestMeasure
  // {
  //   //! Theta
  //   static constexpr size_t Theta = 0;
  //   //! Phi
  //   static constexpr size_t Phi = 1;

  //   //! ChiSqureTest Transform Func
  //   template <typename T>
  //   void operator() (const T x0[N_X], T z0[N_CHISQURE])
  //   {
  //     z0[ChiSqureTestMeasure::Theta] = ceres::atan2(x0[Predict::Y], x0[Predict::X]);
  //     z0[ChiSqureTestMeasure::Phi] = ceres::atan2(x0[Predict::Z], ceres::sqrt(x0[Predict::X]*x0[Predict::X] + x0[Predict::Y]*x0[Predict::Y]));
  //   }
  // };
  
  struct StateNoise
  {
    double sigmaSq_x;
    double sigmaSq_y;
    double sigmaSq_z;
    double sigmaSq_pz;
    double sigmaSq_alpha;
    double sigmaSq_r;
  };

  struct MeasureNoise
  {
    double sigmaSq_x;
    double sigmaSq_theta;
    double sigmaSq_phi;
    double sigmaSq_alpha;
  };

private:
  double ChiSquare_threshold_{};
  size_t ChiSquare_err_count_{};
  size_t not_normal_count_{};
  StateNoise state_noise_{};
  MeasureNoise measure_noise_{};
  VectorX  Xe_    = VectorX::Zero();      // 估计状态变量
  VectorX  Xp_    = VectorX::Zero();      // 预测状态变量
  MatrixXX F_     = MatrixXX::Identity(); // 预测雅克比
  MatrixZX H_     = MatrixZX::Zero();     // 观测雅克比
  MatrixXX P_     = MatrixXX::Identity(); // 状态协方差
  MatrixXX Pinit_ = MatrixXX::Identity(); // 初始状态协方差
  MatrixXX Q_     = MatrixXX::Identity(); // 预测过程协方差
  MatrixZZ R_     = MatrixZZ::Identity(); // 观测过程协方差
  std::vector<MatrixZZ> Rs_;              // 观测过程协方差组
  MatrixXZ K_     = MatrixXZ::Zero();     // 卡尔曼增益
  VectorZ  Zp_    = VectorZ::Zero();      // 预测观测量
public:
  EKF(double ChiSquare_threshold, const VectorX &X_init = VectorX::Zero())
  : ChiSquare_threshold_(ChiSquare_threshold), Xe_(X_init)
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
  ~EKF() = default;

  size_t ChiSquare_err_count() const { return ChiSquare_err_count_; }
  size_t not_normal_count() const { return not_normal_count_; }
  VectorX Xe() const { return Xe_; }
  VectorX Xp() const { return Xp_; }

  bool isnormal()
  {
    if (!Xe_.array().isFinite().any()) return false;
    if (!Xp_.array().isFinite().any()) return false;
    if (!Zp_.array().isFinite().any()) return false;
    if (!F_.array().isFinite().any())  return false;
    if (!H_.array().isFinite().any())  return false;
    if (!P_.array().isFinite().any())  return false;
    if (!Q_.array().isFinite().any())  return false;
    if (!R_.array().isFinite().any())  return false;
    if (!K_.array().isFinite().any())  return false;
    return true;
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

  MatrixZZ updateR(Eigen::Vector3d camera_point, Eigen::Quaterniond camera2odom_q, MeasureNoise measure_noise)
  {
    const auto& [sigma_r_2, sigma_theta_2, sigma_phi_2, sigma_alpha_2] = measure_noise;
    const double c_x = camera_point.x();
    const double c_y = camera_point.y();
    const double c_z = camera_point.z();
    const double r = std::sqrt(c_x * c_x + c_y * c_y + c_z * c_z);
    const double sin_theta = std::sqrt(c_x * c_x + c_y * c_y) / r;
    const double cos_theta = c_z / r;

    const double sin_phi = c_y / std::sqrt(c_x * c_x + c_y *c_y);
    const double cos_phi = c_x / std::sqrt(c_x * c_x + c_y * c_y);
    const double sin_theta_2 = sin_theta * sin_theta;
    const double cos_theta_2 = cos_theta * cos_theta;

    const double sin_phi_2 = sin_phi * sin_phi;
    const double cos_phi_2 = cos_phi * cos_phi;

    const double r_2 = r * r;
    const double sigma_1 = r_2 * sigma_phi_2 * sin_phi_2 * sin_theta_2 + r_2 * sigma_theta_2 * cos_phi_2 * cos_theta_2 + sigma_r_2 * sin_theta_2 * cos_phi_2;
    const double sigma_2 = - r_2 * sigma_phi_2 * sin_phi * sin_theta_2 * cos_phi + r_2 * sigma_theta_2 * sin_phi * cos_phi * cos_theta_2 + sigma_r_2 * sin_phi * sin_theta_2 * cos_phi; 
    const double sigma_3 = - r_2 * sigma_theta_2 * sin_theta * cos_phi * cos_theta + sigma_r_2 * sin_theta * cos_phi * cos_theta;
    const double sigma_4 = r_2 * sigma_phi_2 * sin_theta_2 * cos_phi_2 + r_2 * sigma_theta_2 * sin_phi_2 * cos_theta_2 + sigma_r_2 * sin_phi_2 * sin_theta_2 ;
    const double sigma_5 = - r_2 * sigma_theta_2 * sin_phi * sin_theta * cos_theta + sigma_r_2 * sin_phi * sin_theta * cos_theta;
    const double sigma_6 =  r_2 * sigma_theta_2 * sin_theta_2 + sigma_r_2 * cos_theta_2;
    
    Eigen::Matrix3d camera_R;
    camera_R <<
      sigma_1,   sigma_2,  sigma_3,
      sigma_2,   sigma_4,  sigma_5,
      sigma_3,   sigma_5,  sigma_6;

    const auto& C_c2o = camera2odom_q.toRotationMatrix();
    const auto& R_k = C_c2o * camera_R * C_c2o.transpose();
    R_ <<
      R_k(0,0),  R_k(0,1),  R_k(0,2), 0,
      R_k(1,0),  R_k(1,1),  R_k(1,2), 0,
      R_k(2,0),  R_k(2,1),  R_k(2,2), 0,
      0,         0,         0,        sigma_alpha_2;
    return R_;
  }

  std::vector<MatrixZZ> updateRs(std::vector<Eigen::Vector3d> camera_points, Eigen::Quaterniond camera2odom_q, MeasureNoise measure_noise)
  {
    const auto& [sigma_r_2, sigma_theta_2, sigma_phi_2, sigma_alpha_2] = measure_noise;
    Rs_.clear();
    for (const auto& camera_point : camera_points)
    {
      const double c_x = camera_point.x();
      const double c_y = camera_point.y();
      const double c_z = camera_point.z();
      const double r = std::sqrt(c_x *c_x + c_y * c_y + c_z * c_z);

      const double sin_theta = std::sqrt(c_x * c_x + c_y * c_y) / r;
      const double cos_theta = c_z / r;

      const double sin_phi = c_y / std::sqrt(c_x * c_x + c_y *c_y);
      const double cos_phi = c_x / std::sqrt(c_x * c_x + c_y * c_y);

      const double sin_theta_2 = sin_theta * sin_theta;
      const double cos_theta_2 = cos_theta * cos_theta;

      const double sin_phi_2 = sin_phi * sin_phi;
      const double cos_phi_2 = cos_phi * cos_phi;

      const double r_2 = r * r;
      const double sigma_1 = r_2 * sigma_phi_2 * sin_phi_2 * sin_theta_2 + r_2 * sigma_theta_2 * cos_phi_2 * cos_theta_2 + sigma_r_2 * sin_theta_2 * cos_phi_2;
      const double sigma_2 = - r_2 * sigma_phi_2 * sin_phi * sin_theta_2 * cos_phi + r_2 * sigma_theta_2 * sin_phi * cos_phi * cos_theta_2 + sigma_r_2 * sin_phi * sin_theta_2 * cos_phi; 
      const double sigma_3 = - r_2 * sigma_theta_2 * sin_theta * cos_phi * cos_theta + sigma_r_2 * sin_theta * cos_phi * cos_theta;
      const double sigma_4 = r_2 * sigma_phi_2 * sin_theta_2 * cos_phi_2 + r_2 * sigma_theta_2 * sin_phi_2 * cos_theta_2 + sigma_r_2 * sin_phi_2 * sin_theta_2 ;
      const double sigma_5 = - r_2 * sigma_theta_2 * sin_phi * sin_theta * cos_theta + sigma_r_2 * sin_phi * sin_theta * cos_theta;
      const double sigma_6 =  r_2 * sigma_theta_2 * sin_theta_2 + sigma_r_2 * cos_theta_2;
      
      Eigen::Matrix3d camera_R;
      camera_R <<
        sigma_1,   sigma_2,  sigma_3,
        sigma_2,   sigma_4,  sigma_5,
        sigma_3,   sigma_5,  sigma_6;


      const auto& C_c2o = camera2odom_q.toRotationMatrix();
      const auto& R_k = C_c2o * camera_R * C_c2o.transpose();
      MatrixZZ R;
      R <<
        R_k(0,0),  R_k(0,1),  R_k(0,2), 0,
        R_k(1,0),  R_k(1,1),  R_k(1,2), 0,
        R_k(2,0),  R_k(2,1),  R_k(2,2), 0,
        0,         0,         0,        sigma_alpha_2;
      Rs_.emplace_back(R);
    }
    return Rs_;
  }

  template<class TransformFunc>
  VectorX update(TransformFunc &&func, const VectorZ &Z)
  {
    // Preprocess Measure
    // VectorZ after_process_z;
    // {
    //   const double after_process_alpha = matchAlpha(
    //     std_rad(Z[Measure::ALPHA]),
    //     Xe_[Predict::ALPHA]);
      
    //   after_process_z <<
    //     Z[Measure::X],
    //     Z[Measure::Y],
    //     Z[Measure::Z],
    //     after_process_alpha;
    // }

    // Adaptive Get Jacobian H and Zp
    {
      ceres::Jet<double, N_X> Xp_auto_jet[N_X];
      for (int i = 0; i < N_X; i++)
      {
        Xp_auto_jet[i].a = Xp_[i];
        Xp_auto_jet[i].v[i] = 1;
      }
      // Match predict alpha to measure
      // Xp_auto_jet[Predict::ALPHA].a = matchAlpha(
      //   Xp_[Predict::ALPHA],
      //   std_rad(Z[Measure::ALPHA]));
      
      ceres::Jet<double, N_X> Zp_auto_jet[N_Z];
      func(Xp_auto_jet, Zp_auto_jet);
      for (int i = 0; i < N_Z; i++)
      {
        Zp_[i] = Zp_auto_jet[i].a;
        H_.block(i, 0, 1, N_X) = Zp_auto_jet[i].v.transpose();
      }
      // Zp_[Measure::ALPHA] = Xp_[Predict::ALPHA];
    }

    K_ = P_ * H_.transpose() * (H_ * P_ * H_.transpose() + R_).inverse();

    EKF::VectorZ errZ;
    errZ[Measure::X]     = Z[Measure::X]     - Zp_[Measure::X];
    errZ[Measure::Y]     = Z[Measure::Y]     - Zp_[Measure::Y];
    errZ[Measure::Z]     = Z[Measure::Z]     - Zp_[Measure::Z];
    errZ[Measure::ALPHA] = std_rad(Z[Measure::ALPHA] - Zp_[Measure::ALPHA]);

    Xe_ = Xp_ + K_ * (errZ);
    P_ = (MatrixXX::Identity() - K_ * H_) * P_;

    if (!isnormal())
    {
      reset();
      ++not_normal_count_;
    }
    return Xe_;
  }

  int findBestArmorId(const VectorZ &Z, const std::vector<int> &possible_armor_ids)
  {
    int best_armor_id = possible_armor_ids.front();
    double min_chi_square = std::numeric_limits<double>::max();
    for (int possible_armor_id : possible_armor_ids)
    {
      ceres::Jet<double, N_X> Xp_auto_jet[N_X];
      for (int i = 0; i < N_X; i++)
      {
        Xp_auto_jet[i].a = Xp_[i];
        Xp_auto_jet[i].v[i] = 1;
      }

      Xp_auto_jet[Predict::ALPHA].a = std_rad(Xp_[Predict::ALPHA]);
     
      ceres::Jet<double, N_X> Zp_auto_jet[N_Z];

      EKF::Measure measure(possible_armor_id);
      measure(Xp_auto_jet, Zp_auto_jet);

      VectorZ Zp_tmp;
      MatrixZX Hp_tmp;

      for(int i = 0; i < N_Z; i++)
      {
        Zp_tmp[i] = Zp_auto_jet[i].a;
        Hp_tmp.block(i, 0, 1, N_X) = Zp_auto_jet[i].v.transpose(); 
      }
      Zp_tmp[Measure::ALPHA] = std_rad(Zp_tmp[Measure::ALPHA]);
    
      // std::clog << Xp_[Predict::ALPHA];
      VectorZ after_process_z;
      after_process_z <<
        Z[Measure::X],
        Z[Measure::Y],
        Z[Measure::Z],
        Z[Measure::ALPHA];

      VectorZ err_Z;
      err_Z[Measure::X] = Z[Measure::X] - Zp_tmp[Measure::X];
      err_Z[Measure::Y] = Z[Measure::Y] - Zp_tmp[Measure::Y];
      err_Z[Measure::Z] = Z[Measure::Z] - Zp_tmp[Measure::Z];
      double alpha_meas = std_rad(Z[Measure::ALPHA]);
      double alpha_pred = std_rad(Zp_tmp[Measure::ALPHA]);
      err_Z[Measure::ALPHA] = std_rad(alpha_meas - alpha_pred);

      double x_weight = 0.8;
      double y_weight = 0.8;
      double z_weight = 0.8;
      double alpha_weight = 1.2;

      VectorZ err_Z_weighted;
      err_Z_weighted[Measure::X] = err_Z[Measure::X] * x_weight;
      err_Z_weighted[Measure::Y] = err_Z[Measure::Y] * y_weight;
      err_Z_weighted[Measure::Z] = err_Z[Measure::Z] * z_weight;
      err_Z_weighted[Measure::ALPHA] = err_Z[Measure::ALPHA] * alpha_weight;

      MatrixZZ D = Hp_tmp * P_ * Hp_tmp.transpose() + R_;
      double chi_square = err_Z_weighted.transpose() * D.inverse() * err_Z_weighted;

      last_chi_square[possible_armor_id] = chi_square;

      if(chi_square < min_chi_square)
      {
        min_chi_square = chi_square;
        best_armor_id = possible_armor_id;
      }
      Zp_debug[possible_armor_id] = Zp_tmp[Measure::ALPHA];
    }

    return best_armor_id;
  }

  template<class TransformFunc>
  VectorX update(TransformFunc &&func, const VectorZ &Z, int pair_id)
  {
    // Preprocess Measure
    VectorZ after_process_z;
    {
      const double after_process_alpha = matchAlpha(
        std_rad(Z[Measure::ALPHA]),
        Xe_[Predict::ALPHA],
        pair_id);
      
      after_process_z <<
        Z[Measure::X],
        Z[Measure::Y],
        Z[Measure::Z],
        after_process_alpha;
      
    }

    // Adaptive Get Jacobian H and Zp
    {
      ceres::Jet<double, N_X> Xp_auto_jet[N_X];
      for (int i = 0; i < N_X; i++)
      {
        Xp_auto_jet[i].a = Xp_[i];
        Xp_auto_jet[i].v[i] = 1;
      }
      // Match predict alpha to measure
      Xp_auto_jet[Predict::ALPHA].a = matchAlpha(
        Xp_[Predict::ALPHA],
        std_rad(Z[Measure::ALPHA]),
        pair_id);
      
      ceres::Jet<double, N_X> Zp_auto_jet[N_Z];
      func(Xp_auto_jet, Zp_auto_jet);
      for (int i = 0; i < N_Z; i++)
      {
        Zp_[i] = Zp_auto_jet[i].a;
        H_.block(i, 0, 1, N_X) = Zp_auto_jet[i].v.transpose();
      }
      Zp_[Measure::ALPHA] = Xp_[Predict::ALPHA];
    }

    K_ = P_ * H_.transpose() * (H_ * P_ * H_.transpose() + R_).inverse();

    EKF::VectorZ errZ = after_process_z - Zp_;
    errZ[Measure::ALPHA] = std_rad(errZ[Measure::ALPHA]);
    // if (ChiSquareTest(errZ) > ChiSquare_threshold_)
    // {
    //   ++ChiSquare_err_count_;
    //   P_ = Pinit_;
    //   Xe_ = H_.transpose() * Z;
    //   return Xe_;
    // }

    Xe_ = Xp_ + K_ * (errZ);
    P_ = (MatrixXX::Identity() - K_ * H_) * P_;

    if (!isnormal())
    {
      reset();
      ++not_normal_count_;
    }
    return Xe_;
  }
  
  // template<class TransformFunc>
  // VectorX update(TransformFunc &&func, const std::vector<VectorZ> &Zs)
  // {
  //   // Preprocess Measure
  //   std::vector<VectorZ> after_process_zs;
    

  //   ceres::Jet<double, N_X> Xp_auto_jet[N_X];
  //   for (int i = 0; i < N_X; i++)
  //   {
  //     Xp_auto_jet[i].a = Xp_[i];
  //     Xp_auto_jet[i].v[i] = 1;
  //   }
  //   ceres::Jet<double, N_X> Zp_auto_jet[N_Z];
  //   func(Xp_auto_jet, Zp_auto_jet);
  //   for (int i = 0; i < N_Z; i++)
  //   {
  //     Zp_[i] = Zp_auto_jet[i].a;
  //     H_.block(i, 0, 1, N_X) = Zp_auto_jet[i].v.transpose();
  //   }

  //   size_t better_id = 0;
  //   double min_chi_square = std::numeric_limits<double>::max();
  //   for (size_t id = 0; id < Zs.size(); ++id)
  //   {
  //     const auto& errZ = Zs.at(id) - Zp_;
  //     if (ChiSquareTest(errZ, Rs_.at(id)) < min_chi_square)
  //     {
  //       better_id = id;
  //       min_chi_square = ChiSquareTest(Zs.at(id) - Zp_);
  //     }
  //   }
  //   const auto& Z = Zs.at(better_id);
    
  //   const auto& R = Rs_.at(better_id);
  //   const auto& errZ = Z - Zp_;
  //   K_ = P_ * H_.transpose() * (H_ * P_ * H_.transpose() + R).inverse();
  //   if (ChiSquareTest(errZ) > ChiSquare_threshold_)
  //   {
  //     ++ChiSquare_err_count_;
  //     P_ = Pinit_;
  //     Xe_ = H_.transpose() * Z;
  //     return Xe_;
  //   }

  //   Xe_ = Xp_ + K_ * (errZ);
  //   P_ = (MatrixXX::Identity() - K_ * H_) * P_;

  //   if (!isnormal())
  //   {
  //     reset();
  //     ++not_normal_count_;
  //   }
  //   return Xe_;
  // }

  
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

using EKFSharePtr = std::shared_ptr<EKF>;
} // namespace tracker
} // namespace rm

#endif // TRACKER_NORMAL_SPINNING_MODEL_LKF_HPP_