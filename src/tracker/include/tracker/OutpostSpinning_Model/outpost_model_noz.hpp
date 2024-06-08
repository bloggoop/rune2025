#ifndef KALMAN_FILTER_OUTPOST_MODEL_NOZ_HPP
#define KALMAN_FILTER_OUTPOST_MODEL_NOZ_HPP

#include <chrono>
#include <iostream>
#include <Eigen/Dense>
#include <cmath>
#define N_State 6
#define N_Measure 3
#define N_Noise 3+4
namespace Outpost_Model
{
    //template<int N_State, int N_Measure>
    class EKF
    {
        public:
        using State = Eigen::Matrix<double, N_State ,1>;// x dx y dy theta dtheta
        using Measure = Eigen::Matrix<double, N_Measure ,1>;//x y z theta
        using MatrixSS = Eigen::Matrix<double, N_State, N_State>;
        using MatrixMS = Eigen::Matrix<double, N_Measure, N_State>;
        using MatrixSM = Eigen::Matrix<double, N_State, N_Measure>;
        using MatrixMM = Eigen::Matrix<double, N_Measure, N_Measure>;
        using MatrixNoise = Eigen::Matrix<double, N_Noise, 1>;
        explicit EKF(const State &S0 = State::Zero())
            : S_e(S0), Q(MatrixSS::Identity()), P(MatrixSS::Identity()*2345675433), R(MatrixMM::Identity())
            {
                //none
            }
        State predict(const std::chrono::microseconds& sampling_time)
        {
            //获取矩阵
            const double t  = sampling_time.count() / 1e6; // seconds
            const double t2 = t * t;
            const double t3 = t * t * t;
            A <<
            1, t, 0, 0, 0, 0,
            0, 1, 0, 0, 0, 0,
            0, 0, 1, t, 0, 0,
            0, 0, 0, 1, 0, 0,
            0, 0, 0, 0, 1, t,
            0, 0, 0, 0, 0, 1;

            const double sx_2=sigma_s_x;
            const double sy_2=sigma_s_y;
            const double st_2=sigma_s_theta;
            Q <<
            t3*sx_2/3,  t2*sx_2/2,  0,          0,          0,         0,
            t2*sx_2/2,  t*sx_2,     0,          0,          0,         0,
            0,          0,          t3*sy_2/3,  t2*sy_2/2,  0,         0,
            0,          0,          t2*sy_2/2,  t*sy_2,     0,         0,
            0,          0,          0,          0,          t3*st_2/3, t2*st_2/2,
            0,          0,          0,          0,          t2*st_2/2, t*st_2;
            //获取矩阵
            S_p=A*S_e;
            P=A*P*A.transpose()+Q;
            return S_p;
        }
        State update(const Measure & M, const Measure & Camera_M, const Eigen::Matrix<double, 3, 3> & rot_camera2odom=Eigen::Matrix<double, 3, 3>::Identity(), const double & input_theta=0)
        {
            // double theta = S_p(4) + id_ * (M_PI / 3.0 * 2);
            double theta = input_theta;
            //获取矩阵
            H<<
            1,0,0,0, 0.2765*sin(theta),0,
            0,0,1,0,-0.2765*cos(theta),0,
            0,0,0,0,1,                 0;

            
            M_p <<
            S_p(0)-0.2765*cos(theta),
            S_p(2)-0.2765*sin(theta),
            S_p(4);
             

            const double c_x = Camera_M(0);
            const double c_y = Camera_M(1);
            const double c_z = Camera_M(2);
            const double camera_x_2 =  c_x * c_x;
            const double tan_alpha  =  c_y / c_x;
            const double tan_beta    =  c_z / c_x;

            const double tan_alpha_2 = tan_alpha * tan_alpha;
            const double tan_beta_2   = tan_beta   * tan_beta;

            const double cos_alpha = c_x / std::sqrt( c_y*c_y + c_x*c_x );
            const double cos_beta   = c_x / std::sqrt( c_z*c_z + c_x*c_x );

            const double cos_alpha_4 = cos_alpha * cos_alpha * cos_alpha * cos_alpha;
            const double cos_beta_4   = cos_beta * cos_beta * cos_beta * cos_beta;

            const double sigma_m_x_2     = sigma_m_x;
            const double sigma_m_alpha_2 = sigma_m_alpha;
            const double sigma_m_beta_2  = sigma_m_beta;
            const double sigma_m_theta_2 = sigma_m_theta;

            const double sigma_1 = sigma_m_x_2 * tan_beta * tan_alpha;
            const double sigma_2 = sigma_m_x_2 * tan_alpha;
            const double sigma_3 = sigma_m_x_2 * tan_beta;
            const double sigma_4 = sigma_m_x_2 * tan_alpha_2 + sigma_m_alpha_2*camera_x_2/cos_alpha_4;
            const double sigma_5 = sigma_m_x_2 * tan_beta_2 + sigma_m_beta_2*camera_x_2/cos_beta_4;

            Eigen::Matrix<double, 3, 3> R_c;
            R_c<<
            sigma_m_x_2, sigma_2,  sigma_3,
            sigma_2,     sigma_4,  sigma_1,
            sigma_3,     sigma_1,  sigma_5;

            auto R_k=rot_camera2odom*R_c*rot_camera2odom.transpose();
            R <<
            R_k(0,0),  R_k(0,1),  0, 
            R_k(1,0),  R_k(1,1),  0, 
            0,         0,         sigma_m_theta_2;
            //获取矩阵

            K=P*H.transpose()*((H*P*H.transpose()+R).inverse());
            Measure z_residual=M-M_p;
            z_residual(2)=std_rad(z_residual(2));
            S_e=S_p+K*(z_residual);
            P=(MatrixSS::Identity()-K*H)*P;
            return S_e;
        }
        double std_rad(double angle)
        {
            double res = std::fmod(angle + M_PI, 2*M_PI);
            return res + ((res <= 0.0) ? M_PI : -M_PI);
        }
        void updateNoise(const MatrixNoise & Noise)
        {
            sigma_s_x    =Noise(0);
            sigma_s_y    =Noise(1);
            sigma_s_theta=Noise(2);

            sigma_m_x    =Noise(3);
            sigma_m_alpha=Noise(4);
            sigma_m_beta =Noise(5);
            sigma_m_theta=Noise(6);
        }

        bool isnormal()
        {
            if (!S_e.array().isFinite().any()) return false;
            if (!S_p.array().isFinite().any()) return false;
            if (!M_p.array().isFinite().any()) return false;
            if (!A.array().isFinite().any())  return false;
            if (!H.array().isFinite().any())  return false;
            if (!P.array().isFinite().any())  return false;
            if (!Q.array().isFinite().any())  return false;
            if (!R.array().isFinite().any())  return false;
            if (!K.array().isFinite().any())  return false;
            return true;
        }
        State S_e;
        State S_p;
        Measure M_p;
        MatrixSS A;
        MatrixSS Q;
        MatrixSS P;
        MatrixSM K;
        MatrixMS H;
        MatrixMM R;
        int id_;
        int label_;

        double sigma_s_x    =0.00001;
        double sigma_s_y    =0.00001;
        double sigma_s_theta=0.0000001;

        double sigma_m_x    =0.003;
        double sigma_m_alpha=0.003;
        double sigma_m_beta =0;
        double sigma_m_theta=0.003;
    };
}
#endif //KALMAN_FILTER_SPINNING_MODEL_HPP