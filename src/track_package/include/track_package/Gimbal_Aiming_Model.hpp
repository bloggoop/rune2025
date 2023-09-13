#ifndef GIMBAL_AIMING_MODEL_HPP_
#define GIMBAL_AIMING_MODEL_HPP_
#define _USE_MATH_DEFINES
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <iostream>
#ifndef RADIAN_COEF
#define RADIAN_COEF 57.295779513
#endif
namespace rm
{
    class GimbalAimModel
    {
    private:
        enum
        {
            cvMode = 1
        };
        enum
        {
            NormalSpeedSpinning,
            HighSpeedSpinning
        };
        enum ObjectType
        {
            UNKNOWN_ARMOR = 0,
            SMALL_ARMOR = 1,
            BIG_ARMOR = 2,
            RUNE_WING = 3,
            RUNE_CENTRE = 4
        };

        enum TgtPosPredictStatus
        {
            TgtLost = 0,
            TgtTracking,
            TgtSwitch,
            TgtConjecture,
        };

        enum
        {
            BALANCE_2 = 2,
            OUTPOST_3,
            NORMAL_4
        };
        enum miniPC_Mode
        {
            NORMAL = 0,
            HIT_OUTPOST,
            HIT_1_2,
            HIT_6,
        };

        static const int x_size_s = 8;
        static const int z_size_s = 3;
        static const int u_size_s = 0;
        static const int x_size = 6;
        static const int z_size = 3;
        static const int u_size = 0;
        static const int Q_FRAME_LEN = 120;
        int xSize; //
        int uSize; //
        int zSize; //
        bool skipXhatMinusUpdate[2];
        bool skipPminusUpdate[2];
        bool skipSetK[2];
        bool skipXhatUpdate[2];
        bool skipPUpdate[2];
        uint8_t measurementValidNum;
        uint8_t useAutoAdjustment;
        uint8_t mode;
        uint8_t lastMode;
        uint8_t status;
        uint8_t posPredictLastStatus;
        uint8_t isSpinning;
        uint8_t useAccelPredict;       //
        uint8_t useTwicePredict;       //
        uint8_t useCovariance;         //
        uint8_t useSpinningTgtPredict; //
        uint8_t UseAccelPredict;
        uint8_t posPredictstatus;
        uint32_t posPredictTgtSwitchPeriod_ms;
        uint32_t posPredictTgtSwitchTick_ms;
        double posPredictTrackingTimeStamp;
        Eigen::VectorXd xHat; // �?以先声明不确定的动态矩阵，然后在方法函数里�?定其大小
        Eigen::VectorXd xHatMinus;
        Eigen::VectorXd z;
        Eigen::VectorXd u;
        Eigen::MatrixXd F;
        Eigen::MatrixXd B;
        Eigen::MatrixXd H; // 线性模型固定，非线性模型需要更�?
        Eigen::MatrixXd Q;
        Eigen::MatrixXd P;
        Eigen::MatrixXd PMinus;
        Eigen::MatrixXd R;
        Eigen::MatrixXd K;
        Eigen::VectorXd FilteredValue;

        Eigen::VectorXd xHat_s; // �?以先声明不确定的动态矩阵，然后在方法函数里�?定其大小
        Eigen::VectorXd xHatMinus_s;
        Eigen::VectorXd z_s;
        Eigen::VectorXd u_s;
        Eigen::MatrixXd F_s;
        Eigen::MatrixXd B_s;
        Eigen::MatrixXd H_s; // 线性模型固定，非线性模型需要更�?
        Eigen::MatrixXd Q_s;
        Eigen::MatrixXd P_s;
        Eigen::MatrixXd PMinus_s;
        Eigen::MatrixXd R_s;
        Eigen::MatrixXd K_s;
        Eigen::VectorXd FilteredValue_s;

        Eigen::MatrixXd Ccb;
        Eigen::MatrixXd Cbn;
        Eigen::MatrixXd Rc; // 相机系下的量测噪声协方差矩阵
        Eigen::MatrixXd jacobMatrix;
        Eigen::MatrixXd resErr;
        Eigen::Vector3d cameraFrame;
        Eigen::Vector3d bodyFrame;
        Eigen::Vector3d earthFrame;
        Eigen::Vector3d earthVel;
        Eigen::MatrixXd spinningInitP;
        Eigen::MatrixXd initP;
        Eigen::MatrixXd initQ;
        uint32_t posPredictLostCount;
        uint32_t switchCount;
        uint32_t posPredictTrackingCount;
        double targetTheta;
        uint8_t armorNum;
        double posPredictCenter[3];
        double posPredictCenterVel[3];
        double posPredictTheta;
        double posPredictThetaDot;
        double posPredictR;
        double posPredictPreTargetTheta;
        double posPredictPreTargetEarthFrame[3];
        double posPredictTgtHeight;
        double posPredictDeltaHeight;

        uint8_t posPredictSpinningTgtValid;
        uint8_t spinningCount;
        uint8_t spinningCountThreshold;
        uint8_t hitSpinningSpinningSpeedStatus;
        double spinningPosPredictArmorYaw[4];
        double spinningPosPredictArmorHeight[4];
        double spinningPosPredictTheta;
        double spinningPosPredictThetaDot;
        double spinningPosPredictCenter[3];
        double spinningPosPredictCenterVel[3];
        double spinningPosPredictR;
        double spinningThresholdScale;
        double spinningVelocityThreshold;
        double spinningThreshold;

        double posPredictAccel[3];
        double posPredictVelocity[3];
        double posPredictPosition[3];
        double posPredictXOYVelocity;
        double posPredictDistance;
        double posPredictHorizontalDistance;
        double posPredictHorizontalDistanceDot;
        double posPredictForwardTime;
        double FrameDelayToINS;
        double posPredictYawPosition;
        double posPredictPitchPosition;
        double posPredictBulletVelocity;
        uint8_t SpinningSpeedStatus;

        double posPredictHeightLPF;
        double posPredictAccLPF;                   ////
        double posPredictHorizontalDistanceLPF;    ////
        double posPredictHorizontalDistanceDotLPF; ////
        double posPredictTgtHeightDot;
        double sigmaSqY;     //
        double sigmaSqPhi;   //
        double sigmaSqTheta; //
        double sigmaQ[3];    ////
        double spinningSigmaQ[4];
        double sigmaSqYaw;
        double sigmaYaw;                    ////
        double offsetCorrectionCameraYaw;   ////
        double offsetCorrectionCameraPitch; ////
        double offsetCorrectionCameraRoll;  ////
        double offsetCorrectionBulletYaw;
        double offsetCorrectionBulletPitch;
        double offsetCorrectionAxis_offset;
        double offsetCorrectionCamX; ////
        double offsetCorrectionCamY; ////
        double offsetCorrectionCamZ; ////
        double bulletModelK;         //
        /*要给接收四元数留接口*/
        Eigen::Quaterniond q[Q_FRAME_LEN];

        // 获取时间戳的函数
        std::function<long long(void)> get_timestamp_func_;

    public:
        GimbalAimModel(const std::function<long long(void)> get_timestamp_func);
        ~GimbalAimModel();
        void GetRc(double camera_x, double camera_y, double camera_z);
        void MeasurementUpdate_kf(const Eigen::MatrixXd &z_data); // 外部
        void xHatMinusUpdate_kf();
        void PMinusUpdate_kf();
        void KUpdate_kf();
        void xHatUpdate_kf();
        void PUpdate_kf();
        void TempRUpdate_kf();
        void TempHUpdate_kf();

        /*
         * 输入：量测矩�?
         * 输出：滤波�?
         */
        Eigen::MatrixXd KalmanFilterUpdate(const Eigen::MatrixXd &z_data);
        // void KalmanFilterUpdate(const Eigen::MatrixXd& z_data);
        // void EstUpdate(double dt, const Eigen::Matrix3d& earth_frame, const Eigen::Matrix3d& earth_vel, const Eigen::Quaterniond& q_);
        void EstUpdate(const double dt, const double camera_frame[3], const double vec[3], const Eigen::Quaterniond &q_);
        void ChiSquareTest();
        void TgtMotionEst_Reset(double *new_position);
        void ChassisEstReset(const double *earthframe, const double theta);
        uint8_t isTargetSpinning();
        double BallisticModel(double xValue, double vValue, double pitch);
        void Check_Target_Status(double dt);
        double BallisticCompensation(double xValue, double yValue, double yDotValue, double vValue, double *forwardTime);
        void AimAssist_Get_Target();
        double *cvModelUpdate(double dt, const double camera_frame[3], const double vec[3], const Eigen::Quaterniond &q_);

        double floatConstrain(double Value, double minValue, double maxValue)
        {
            if (Value < minValue)
                return minValue;
            else if (Value > maxValue)
                return maxValue;
            else
                return Value;
        }

        inline double StdRadian(const double radianAngle)
        {
            return radianAngle + round((0 - radianAngle) / (2 * M_PI)) * (2 * M_PI);
        }

        double AngleProcess(double angle, double theta, uint8_t armor_num)
        {
            for (uint8_t i = 0; i < armor_num; i++)
            {
                if (fabs(StdRadian(StdRadian(angle + i * M_PI * 2 / armor_num) - theta)) < M_PI / armor_num)
                {
                    angle = StdRadian(angle + i * M_PI * 2 / armor_num);
                    break;
                }
            }
            return angle;
        }

        // /**
        //  * @brief ！！！！！！（应�?改）获取时间�? //替换为时间戳获取函数
        //  *
        //  * @return double
        //  */
        // uint32_t GetTick_ms()
        // {
        //     uint32_t time = 0;
        //     return time;
        // }

        double GetDeltaT(uint32_t *cnt_last)
        {
            double cnt_now = 0, dt = 0;
            return dt;
        }
    };
}
#endif
