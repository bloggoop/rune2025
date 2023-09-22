#include "track_package/Gimbal_Aiming_Model.hpp"
#include <chrono>
// #include "Kalman_Filter.h"
namespace rm
{
GimbalAimModel::GimbalAimModel(const std::function<long long(void)> get_timestamp_func)
  : get_timestamp_func_(get_timestamp_func)
{
  useAutoAdjustment = 1;
  xHat = Eigen::VectorXd::Zero(x_size);
  xHatMinus = Eigen::VectorXd::Zero(x_size);
  u = Eigen::VectorXd::Zero(u_size);
  z = Eigen::VectorXd::Zero(z_size);
  F = Eigen::MatrixXd::Identity(x_size, x_size);
  B = Eigen::MatrixXd::Zero(u_size, u_size);
  P = Eigen::MatrixXd::Zero(x_size, x_size);  // need to init
  PMinus = Eigen::MatrixXd::Zero(x_size, x_size);
  H = Eigen::MatrixXd::Zero(z_size, x_size);
  R = Eigen::MatrixXd::Zero(z_size, z_size);
  K = Eigen::MatrixXd::Zero(x_size, z_size);
  Q = Eigen::MatrixXd::Zero(x_size, x_size);  // need to init
  initP = Eigen::MatrixXd::Identity(x_size, x_size);
  FilteredValue = Eigen::VectorXd::Zero(x_size);
  initQ = Eigen::MatrixXd::Zero(x_size, x_size);
  initP << 0.001, 0, 0, 0, 0, 0, 0, 0.1, 0, 0, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 0, 0, 0.1, 0, 0, 0, 0, 0, 0, 0.001, 0, 0,
	  0, 0, 0, 0, 0.1;
  initQ << 0.1, 0, 0, 0, 0, 0, 0, 50.0, 0, 0, 0, 0, 0, 0, 0.1, 0, 0, 0, 0, 0, 0, 50.0, 0, 0, 0, 0, 0, 0, 0.1, 0, 0, 0,
	  0, 0, 0, 50.0;
  P = initP;
  Q = initQ;
  xHat_s = Eigen::VectorXd::Zero(x_size_s);
  xHatMinus_s = Eigen::VectorXd::Zero(x_size_s);
  u_s = Eigen::VectorXd::Zero(u_size_s);
  z_s = Eigen::VectorXd::Zero(z_size_s);
  F_s = Eigen::MatrixXd::Identity(x_size_s, x_size_s);
  B_s = Eigen::MatrixXd::Zero(u_size_s, u_size_s);
  P_s = Eigen::MatrixXd::Zero(x_size_s, x_size_s);  // need to init
  PMinus_s = Eigen::MatrixXd::Zero(x_size_s, x_size_s);
  H_s = Eigen::MatrixXd::Zero(3, 8);
  R_s = Eigen::MatrixXd::Zero(z_size_s, z_size_s);
  K_s = Eigen::MatrixXd::Zero(x_size_s, z_size_s);
  Q_s = Eigen::MatrixXd::Zero(x_size_s, x_size_s);  // need to init
  FilteredValue_s = Eigen::VectorXd::Zero(x_size_s);
  spinningInitP = Eigen::MatrixXd::Identity(x_size_s, x_size_s);
  spinningInitP << 0.0005, 0, 0, 0, 0, 0, 0, 0, 0, 0.0005, 0, 0, 0, 0, 0, 0, 0, 0, 0.0005, 0, 0, 0, 0, 0, 0, 0, 0,
	  0.0005, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0.1, 0, 0, 0, 0, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 0,
	  0, 0, 0, 0.001;
  sigmaQ[0] = 10;
  sigmaQ[1] = 10;
  sigmaQ[2] = 1;
  spinningSigmaQ[0] = 0.0003;
  spinningSigmaQ[1] = 0.0003;
  spinningSigmaQ[2] = 0.1;
  spinningSigmaQ[3] = 0.0001;
  sigmaSqX = 0.005;
  sigmaSqPhi = 0.0001;
  sigmaSqTheta = 0.0002;
  sigmaSqYaw = 0.1;
  posPredictForwardTime = 0.002;

  posPredictBulletVelocity = 28.5;

  posPredictAccLPF = 0.025;
  posPredictHeightLPF = 0.025;
  posPredictHorizontalDistanceLPF = 0.005;
  posPredictHorizontalDistanceDotLPF = 0.1;

  offsetCorrectionCamX = 0;
  offsetCorrectionCamY = 125 / 1000.0;
  offsetCorrectionCamZ = 50 / 1000.0;
  offsetCorrectionAxis_offset = 0;
  offsetCorrectionCameraYaw = 0.0;
  offsetCorrectionCameraPitch = 0.0;
  offsetCorrectionCameraRoll = 0.0;
  offsetCorrectionBulletYaw = -0.5;
  offsetCorrectionBulletPitch = 0.0;
  FrameDelayToINS = 0.0035;	 // !!!!!!杩欎釜鍙橀噺闇�?瑕佹�?濊€冧慨鏀规柟�??!!!!!

  /*if (mode_flag == cvMode)*/
  //{
  Ccb = Eigen::MatrixXd::Zero(z_size, z_size);
  Cbn = Eigen::MatrixXd::Zero(z_size, z_size);
  Rc = Eigen::MatrixXd::Zero(z_size, z_size);
  jacobMatrix = Eigen::MatrixXd::Zero(2, x_size);
  resErr = Eigen::MatrixXd::Zero(2, 1);
  cameraFrame = Eigen::Vector3d::Zero();
  bodyFrame = Eigen::Vector3d::Zero();
  earthFrame = Eigen::Vector3d::Zero();
  earthFrame = Eigen::Vector3d::Zero();
  posPredictAccLPF = 0.025;
  posPredictHorizontalDistanceLPF = 0.005;
  posPredictHorizontalDistanceDotLPF = 0.1;
  //{
  skipXhatUpdate[0] = true;	 // true;
  skipXhatUpdate[1] = true;
  skipSetK[0] = true;
  skipSetK[1] = true;

  R << 0.0001, 0, 0, 0, 0.0001, 0, 0, 0, 0.0001;
}

GimbalAimModel::~GimbalAimModel()
{
}

double* GimbalAimModel::cvModelUpdate(const double dt, const double camera_frame[3], const double earthVel[3],
									  const bool is_only_process)
{
  if (0 == camera_frame[0])
  {
	if (isSpinning)
	{
	  ChassisEstReset(nullptr, 0);
	}
	else
	{
	  TgtMotionEst_Reset(nullptr);
	}
  }
  // std::clog << "Time stamp: " << get_timestamp_func_() << std::endl;
  static uint32_t AimAssist_DWT_Count = 0;	   // unuse
  static double t = 0;						   // 娑�?�強澶鍏堜笉�??
  static double gimbalTargetAngle[5] = { 0 };  // 杈撳�?缁撴�?
  mode = NORMAL;							   // �?″紡
  // dt = GetDeltaT(&AimAssist_DWT_Count); 	   //浣跨敤澶�?儴浼犲叆鍑芥暟杩�?闂�?殧鏇夸唬
  t += dt;									   // 鏃堕棿鍙犲�??
  status = TgtTracking;
  cameraFrame(0) = camera_frame[0];
  cameraFrame(1) = camera_frame[1];
  cameraFrame(2) = camera_frame[2];
  earthFrame(0) = cameraFrame(0);
  earthFrame(1) = cameraFrame(1);
  earthFrame(2) = cameraFrame(2);
  if (0 != camera_frame[0])
	GetRc(cameraFrame(0), cameraFrame(1), cameraFrame(2));
  EstUpdate(dt, camera_frame, earthVel, is_only_process);
  // Check_Target_Status(dt);
  // AimAssist_Get_Target();
  // isTargetSpinning();
  lastMode = mode;
  posPredictLastStatus = status;
  gimbalTargetAngle[0] = posPredictPitchPosition;
  gimbalTargetAngle[1] = posPredictYawPosition;
  gimbalTargetAngle[2] = xHat(0);
  gimbalTargetAngle[3] = xHat(2);
  gimbalTargetAngle[4] = xHat(4);
  return gimbalTargetAngle;
}

void GimbalAimModel::GetRc(double camera_x, double camera_y, double camera_z)
{
  // std::clog << "x: " << camera_x << "\ny: " << camera_y << "\nz: " << camera_z << std::endl;
  double theta = atan2(camera_x, camera_y);
  double phi = atan2(camera_z, camera_y);  //, phi, tantheta, tanphi, costheta, cosphi;
  double tantheta = camera_x / camera_y;
  double tanphi = camera_z / camera_y;
  double costheta = cos(theta);
  double cosphi = cos(phi);

  // std::clog << "theta: " << theta << std::endl;
  // std::clog << "phi: " << phi << std::endl;
  // std::clog << "tantheta: " << tantheta << std::endl;
  // std::clog << "tanphi: " << tanphi << std::endl;
  // std::clog << "costheta: " << costheta << std::endl;
  // std::clog << "cosphi: " << cosphi << std::endl;

  bool useCovariance = true;

  if (useCovariance == true)
  {
	Rc << sigmaSqX, -sigmaSqX * tantheta, sigmaSqX * tanphi, -sigmaSqX * tantheta,
		sigmaSqX * tantheta * tantheta + sigmaSqTheta * camera_x * camera_x / pow(costheta, 4),
		-sigmaSqX * tanphi * tantheta, sigmaSqX * tanphi, -sigmaSqX * tanphi * tantheta,
		sigmaSqX * tanphi * tanphi + sigmaSqPhi * camera_x * camera_x / pow(costheta, 4);
  }
  else
  {
	Rc << 25, 0, 0, 0, 5, 0, 0, 0, 5;
  }
  // std::clog << "Rc: \n" << Rc << std::endl;
}

void GimbalAimModel::ChiSquareTest()
{
  static double TgtSwitchThreshold = 20, dist, xhatMinusDist, xSq, ySq, zSq;
  static uint32_t CatchSwitchCount[2] = { 0 };
  Eigen::VectorXd Check = Eigen::VectorXd::Zero(1);
  Eigen::Matrix<double, 2, 2> tempR;
  Eigen::Vector3d hx = Eigen::Vector3d::Zero();
  Eigen::Vector3d z_hx = Eigen::Vector3d::Zero();
  double chiSquare = 0, xyPositonError = 0;
  uint8_t time_ok = 0;
  static uint8_t enChiSquareTest = 0;
  static float c_x, c_y, yaw, yaw_, r;
  if (!isSpinning)
  {
	tempR << sigmaSqTheta, 0, 0, sigmaSqPhi;
	dist = sqrt(z(0) * z(0) + z(1) * z(1));
	xhatMinusDist = sqrt(xHatMinus(0) * xHatMinus(0) + xHatMinus(2) * xHatMinus(2));
	xSq = xHatMinus(0) * xHatMinus(0);
	ySq = xHatMinus(2) * xHatMinus(2);
	zSq = xHatMinus(4) * xHatMinus(4);
	/*
	 * 00 01  02  03  04  05
	 * 10 11  12  13  14  15
	 */
	jacobMatrix(0, 0) = xHatMinus(2) / (xSq + ySq);
	jacobMatrix(0, 2) = -xHatMinus(0) / (xSq + ySq);
	jacobMatrix(1, 0) = -xHatMinus(0) * xHatMinus(4) / (sqrt(xSq + ySq) * (xSq + ySq + zSq));
	jacobMatrix(1, 2) = -xHatMinus(2) * xHatMinus(4) / (sqrt(xSq + ySq) * (xSq + ySq + zSq));
	jacobMatrix(1, 4) = sqrt(xSq + ySq) / (xSq + ySq + zSq);
	resErr << atan2(xHatMinus(0), xHatMinus(1)),
		atan2(xHatMinus(2), sqrt(xHatMinus(0) * xHatMinus(0) + xHatMinus(1) * xHatMinus(1)));
	Check = resErr.transpose() * (jacobMatrix * PMinus * jacobMatrix.transpose() + tempR).inverse() * resErr;
	xyPositonError =
		sqrt((z(0) - xHatMinus(0)) * (z(0) - xHatMinus(0)) + (z(2) - xHatMinus(2)) * (z(2) - xHatMinus(2)));
	chiSquare = Check(0) * dist;
	// 璁板緱淇敼鏃堕棿鎴筹紒锛侊紒锛侊紒�??
	if ((chiSquare > TgtSwitchThreshold ||
		 (xyPositonError > 0.25 && get_timestamp_func_() - posPredictTrackingTimeStamp > 125)) &&
		enChiSquareTest)
	{
		if (CatchSwitchCount[0] <= 4)
	  	{
			xHat = xHatMinus;
			P = PMinus;
			skipPUpdate[0] = true;
			if (CatchSwitchCount)
		  		status = TgtSwitch;
			CatchSwitchCount[0]++;
			return;
	  	}
	  	else
	  	{
			skipPUpdate[0] = false;
	  	}
	}
	else
	{
	  //!!!璁板緱鏇存柊鏃堕棿鎴?
	  posPredictTrackingTimeStamp = get_timestamp_func_();
	  status = 1;
	  CatchSwitchCount[0] = 0;
	  skipPUpdate[0] = false;
	}

	K = PMinus * H.transpose() * (H * PMinus * H.transpose() + R).inverse();
	xHat = xHatMinus + K * (z - H * xHatMinus);
  }
  else if (isSpinning)
  {
	c_x = xHatMinus_s(0);
	c_y = xHatMinus_s(2);
	yaw = AngleProcess(xHatMinus_s(4), z_s(2), armorNum);
	if (switchCount % 2 == 0)
	  r = xHatMinus_s(6);
	else
	  r = xHatMinus_s(7);
	hx << c_x - r * cos(yaw), c_y - r * sin(yaw), yaw;
	z_hx = z_s - hx;
	if (z_hx(2) > M_PI)
	  z_hx(2) -= 2 * M_PI;
	if (z_hx(2) < -M_PI)
	  z_hx(2) += 2 * M_PI;

	// 鎵撻檧铻哄崱鏂�?�楠屽緟瀹屾�?
	skipPUpdate[1] = false;
	K_s = PMinus_s * H_s.transpose() * (H_s * PMinus_s * H_s.transpose() + R_s).inverse();
	xHat_s = xHatMinus_s + K_s * z_hx;
  }
}
double GimbalAimModel::BallisticCompensation(double xValue, double yValue, double yDotValue, double vValue,
											 double* forwardTime)
{
  static double k;
  static double temp_x, temp_y, dy;
  static double pitch;
  static double gain = 0.6;
  static double t;
  static double heightGain = 0.1;
  static uint8_t useyModel = 0;
  static double t0, vy0, C, h, top_h;
  static double useYdot = 0;
  temp_x = xValue;
  temp_y = yValue;
  k = bulletModelK;
  for (int i = 0; i < 20; i++)
  {
	pitch = atan2(temp_y, temp_x);
	t = BallisticModel(xValue, vValue, pitch);
	// 杩�?鍑洪敊淇濇姢
	if (t < 1e-4f)
	{
	  *forwardTime = 0;
	  return atan2(yValue, xValue) * RADIAN_COEF;
	}

	if (useyModel)
	{
	  // 鑰冭檻鏁板€兼柟鍚戠┖�?�旈樆鍔涙ā鍨嬶紝涓嶅�?濂界�?
	  vy0 = vValue * sin(pitch);
	  if (pitch > 0)
	  {
		t0 = atan(vy0 / sqrt(9.8 / k)) / sqrt(k * 9.8);
		if (t0 > t)
		{
		  C = -1 / k * log(fabs(cos(atan(vy0 / sqrt(9.8 / k)))));
		  h = 1 / k * log(fabs(cos(atan(vy0 * sqrt(k / 9.8)) - sqrt(9.8 * k) * t))) + C;
		}
		else
		{
		  C = -1 / k * log(fabs(cos(atan(vy0 / sqrt(9.8 / k)))));
		  top_h = 1 / k * log(fabs(cos(atan(vy0 * sqrt(k / 9.8)) - sqrt(9.8 * k) * t0))) + C;
		  C = log(2) / k;
		  h = top_h + (1 / k * ((t - t0) * sqrt(9.8 * k) - log(fabs(exp(2 * sqrt(9.8 * k) * (t - t0)) + 1))) + C);
		}
		dy = yValue + yDotValue * t * useYdot - h;
	  }
	  else
		dy = yValue + yDotValue * t * useYdot - (vValue * sin(pitch) * t - 4.9 * t * t);
	}
	else
	{
	  // 楂樺害淇锛岀函绾粡楠屽叕�??忥紝搴斿綋浼樺�??
	  if (yValue > 0.6f)
		dy = yValue + yDotValue * t * useYdot + heightGain * (yValue - 0.6f) - (vValue * sin(pitch) * t - 4.9 * t * t);
	  else
		dy = yValue + yDotValue * t * useYdot - (vValue * sin(pitch) * t - 4.9 * t * t);
	}
	temp_y += dy * gain;

	if (fabs(dy) < 0.005f)
	{
		break;
	}
  }
  pitch = atan2(temp_y, temp_x);
  *forwardTime = t;
  return pitch * RADIAN_COEF;
}

void GimbalAimModel::AimAssist_Get_Target(void)
{
  static double lastBulletSpeed = 0;
  static uint32_t count, highSpinningCount = 0;
  static double pre_target_theta, temp_yaw[4];
  static double min_distance, temp_position_x[4], temp_position_y[4], temp_position_z[4], temp_distance[4];
  static uint8_t min_num;
  double INSPitch = 0;  // !!!!!!姝ゅ搴旀槸浜戝彴姝ゅ埢鐨凱itch瑙掑害锛岃寰椾慨鏀?
  if (posPredictstatus == TgtTracking || posPredictstatus == TgtConjecture)
  {
	posPredictPitchPosition = BallisticCompensation(posPredictHorizontalDistance, posPredictTgtHeight, 0.0,
													posPredictBulletVelocity, &posPredictForwardTime);
	if (!std::isnormal(posPredictPitchPosition))
	  posPredictPitchPosition = 0;
	if (!std::isnormal(posPredictForwardTime))
	  posPredictForwardTime = 0;
	if (isSpinning)
	{
	  if (fabs(spinningPosPredictThetaDot) > 8.0)
		highSpinningCount++;
	  else
		highSpinningCount = 0;

	  if (highSpinningCount > 300)
		hitSpinningSpinningSpeedStatus = HighSpeedSpinning;
	  else
		hitSpinningSpinningSpeedStatus = NormalSpeedSpinning;
	  if (useTwicePredict)
	  {
		pre_target_theta = AngleProcess(spinningPosPredictTheta + spinningPosPredictThetaDot * posPredictForwardTime,
										targetTheta, armorNum);
		// pre_target_theta = StdRadian(spinningPosPredict.theta + spinningPosPredict.theta_dot *
		// posPredictForwardTime);
		min_distance = 50.0;
		for (uint8_t i = 0; i < armorNum; i++)
		{
		  temp_yaw[i] = StdRadian(pre_target_theta + (i * 2 * M_PI) / armorNum);
		  temp_position_x[i] = spinningPosPredictCenter[0] + spinningPosPredictCenterVel[0] * posPredictForwardTime -
							   (1 - SpinningSpeedStatus) * spinningPosPredictR * cos(temp_yaw[i]);
		  temp_position_y[i] = spinningPosPredictCenter[1] + spinningPosPredictCenterVel[1] * posPredictForwardTime -
							   (1 - SpinningSpeedStatus) * spinningPosPredictR * sin(temp_yaw[i]);
		  temp_distance[i] = sqrt(temp_position_x[i] * temp_position_x[i] + temp_position_y[i] * temp_position_y[i]);
		  if (temp_distance[i] < min_distance)
		  {
			min_distance = temp_distance[i];
			min_num = i;
		  }
		}

		posPredictPreTargetTheta = temp_yaw[min_num];
		posPredictPreTargetEarthFrame[0] = temp_position_x[min_num];
		posPredictPreTargetEarthFrame[1] = temp_position_y[min_num];
		posPredictPreTargetEarthFrame[2] = spinningPosPredictArmorHeight[min_num];
		posPredictPitchPosition = BallisticCompensation(
			sqrt(posPredictPreTargetEarthFrame[0] * posPredictPreTargetEarthFrame[0] +
				 posPredictPreTargetEarthFrame[1] * posPredictPreTargetEarthFrame[1]),
			posPredictPreTargetEarthFrame[2], 0, posPredictBulletVelocity, &posPredictForwardTime);
		if (!std::isnormal(posPredictPitchPosition))
		  posPredictPitchPosition = 0;
		if (!std::isnormal(posPredictForwardTime))
		  posPredictForwardTime = 0;
	  }

	  // 锛侊紒锛侊紒锛侊紒�?�ゅ搴旇淇�?
	  posPredictForwardTime += FrameDelayToINS;
	  posPredictForwardTime = floatConstrain(posPredictForwardTime, 0.005, 0.75);

	  pre_target_theta = AngleProcess(spinningPosPredictTheta + spinningPosPredictThetaDot * posPredictForwardTime,
									  targetTheta, armorNum);
	  // pre_target_theta = StdRadian(spinningPosPredict.theta + spinningPosPredict.theta_dot * posPredictForwardTime);
	  min_distance = 50.0;
	  for (uint8_t i = 0; i < armorNum; i++)
	  {
		temp_yaw[i] = StdRadian(pre_target_theta + i * 2 * M_PI / armorNum);
		temp_position_x[i] = spinningPosPredictCenter[0] + spinningPosPredictCenterVel[0] * posPredictForwardTime -
							 (1 - SpinningSpeedStatus) * spinningPosPredictR * cos(temp_yaw[i]);
		temp_position_y[i] = spinningPosPredictCenter[1] + spinningPosPredictCenterVel[1] * posPredictForwardTime -
							 (1 - SpinningSpeedStatus) * spinningPosPredictR * sin(temp_yaw[i]);
		temp_distance[i] = sqrt(temp_position_x[i] * temp_position_x[i] + temp_position_y[i] * temp_position_y[i]);
		if (temp_distance[i] < min_distance)
		{
		  min_distance = temp_distance[i];
		  min_num = i;
		}
	  }

	  // posPredictPreTargetTheta = temp_yaw[min_num];
	  posPredictPreTargetEarthFrame[0] = temp_position_x[min_num];
	  posPredictPreTargetEarthFrame[1] = temp_position_y[min_num];
	  posPredictPreTargetEarthFrame[2] = spinningPosPredictArmorHeight[min_num];
	}
	else
	{
	  if (useTwicePredict)
	  {
		for (uint8_t i = 0; i < 3; i++)
		{
		  posPredictPreTargetEarthFrame[i] =
			  posPredictPosition[i] + posPredictVelocity[i] * posPredictForwardTime +
			  posPredictAccel[i] * posPredictForwardTime * posPredictForwardTime * 0.5 * useAccelPredict;
		}
		posPredictPitchPosition =
			BallisticCompensation(sqrt(posPredictPreTargetEarthFrame[0] * posPredictPreTargetEarthFrame[0] +
									   posPredictPreTargetEarthFrame[1] * posPredictPreTargetEarthFrame[1]),
								  posPredictTgtHeight, 0, posPredictBulletVelocity, &posPredictForwardTime);
		if (!std::isnormal(posPredictPitchPosition))
		  posPredictPitchPosition = 0;
		if (!std::isnormal(posPredictForwardTime))
		  posPredictForwardTime = 0;
	  }
	  //!!!!!璁板緱淇敼鏃堕�?
	  posPredictForwardTime += FrameDelayToINS;
	  posPredictForwardTime = floatConstrain(posPredictForwardTime, 0.005, 0.75);

	  if (posPredictHorizontalDistance > 8.0)
		posPredictForwardTime = 0;
	  for (uint8_t i = 0; i < 3; i++)
	  {
		posPredictPreTargetEarthFrame[i] =
			posPredictPosition[i] + posPredictVelocity[i] * posPredictForwardTime +
			posPredictAccel[i] * posPredictForwardTime * posPredictForwardTime * 0.5f * UseAccelPredict;
	  }
	}
  }
  else
  {
	for (uint8_t i = 0; i < 3; i++)
	  posPredictPreTargetEarthFrame[i] = posPredictPosition[i];
  }

  posPredictYawPosition = atan2(posPredictPreTargetEarthFrame[1], posPredictPreTargetEarthFrame[0]) * RADIAN_COEF;
  if (!std::isnormal(posPredictYawPosition))
	posPredictYawPosition = 0;

  posPredictYawPosition += offsetCorrectionBulletYaw;
  if (status != TgtLost)
	posPredictPitchPosition += offsetCorrectionBulletPitch;

  posPredictPitchPosition = floatConstrain(posPredictPitchPosition, INSPitch - 15, INSPitch + 15);
  if (posPredictYawPosition > 180.0)
	posPredictYawPosition -= -360.0;
  if (posPredictYawPosition < -180.0)
	posPredictYawPosition += 360.0;

  count++;
}

uint8_t GimbalAimModel::isTargetSpinning()
{
  static uint32_t TgtSwitchTimeStamp, spinning_change_timestamp;
  static uint32_t outSpinningCount;
  static double SpinningSwitchPeriodThreshold = 0.4;
  static uint8_t armor_valid, last_spinning;
  uint8_t time_ok = 0;
  if (armorNum == 3)
  {
	isSpinning = 1;
	return isSpinning;
  }
  spinningThresholdScale = (armorNum == 4) ? 3 : 8;
  SpinningSwitchPeriodThreshold = spinningThresholdScale * posPredictDistance / posPredictBulletVelocity * 1000;

  if ((armorNum == 4 && status == TgtLost) || (armorNum == 2 && posPredictLostCount > 600))
	armor_valid = 0;
  else
	armor_valid = 1;
  if (isSpinning == 0)
  {
	last_spinning = isSpinning;
	if (status == TgtSwitch && posPredictLastStatus != TgtSwitch && armor_valid)
	{
	  // 璁板緱娣诲�?�鏃堕棿鎴宠褰�?紒锛侊紒锛侊紒锛?
	  if (get_timestamp_func_() - TgtSwitchTimeStamp < SpinningSwitchPeriodThreshold * (1 + isSpinning * 0.25))
		spinningCount++;
	  else
		spinningCount = spinningCountThreshold - 1;

	  if (spinningCount >= spinningCountThreshold)
	  {
		isSpinning = 1;
		posPredictSpinningTgtValid = 1;
	  }
	  else
		isSpinning = 0;
	  //!!!!!!璁板緱濉�?�鏃堕棿�??
	  TgtSwitchTimeStamp = get_timestamp_func_();
	}
  }
  else
  {
	//!!!!!!璁板緱娣诲�?�鏃堕棿�??
	if (last_spinning == 0)
	  spinning_change_timestamp = get_timestamp_func_();
	uint8_t time_ok_ = 0;

	if (fabs(spinningPosPredictThetaDot) < 1.5 && get_timestamp_func_() - spinning_change_timestamp > 1500)
	  outSpinningCount++;
	else
	  outSpinningCount = 0;

	if (outSpinningCount > 300)
	{
	  isSpinning = 0;
	  outSpinningCount = 0;
	}

	last_spinning = isSpinning;
  }

  return isSpinning;
}
double GimbalAimModel::BallisticModel(double xValue, double vValue, double pitch)
{
  static double vx0 = 0, t = 0;
  static double ft, dft_dt, temp_t;
  uint8_t isUseNewtonIteration = 0;	 // !!!!!璁板緱�??�?鍚墰椤�?�?浠ｆ硶璇曡瘯
  vx0 = vValue * cos(pitch);
  t = (exp(bulletModelK * xValue) - 1) / (bulletModelK * vx0);
  if (t > 1)
	t = 1;
  if (!std::isnormal(t))
	t = 0;
  if (isUseNewtonIteration)
  {
	/*for (int i = 0; i < 20; i++)
	{
		ft = log(k * vx0 * t + 1) / k - x_dot * t - x;
		dft_dt = vx0 / (k * vx0 * t + 1) - t;
		temp_t = t - ft / dft_dt;

		if (temp_t > 1.5f)
			temp_t = 1.5f;
		if (temp_t < 0)
			temp_t = 0;

		t = temp_t;
	}*/
  }
  return t;
}

void GimbalAimModel::Check_Target_Status(double dt)
{
  static uint32_t count = 0;
  double tempEarthFrame[3] = { 0 };
  tempEarthFrame[0] = earthFrame(0);
  tempEarthFrame[1] = earthFrame(1);
  tempEarthFrame[2] = earthFrame(2);
  if (status == TgtTracking)
  {
	if (posPredictLastStatus == TgtLost)
	{
	  // ChassisEstReset(tempEarthFrame, targetTheta);
	  // TgtMotionEst_Reset(tempEarthFrame);
	}
	posPredictTrackingCount++;  // 娌＄�?
  }

  if (status == TgtSwitch)
  {
	posPredictTrackingCount = 0;

	if (posPredictLastStatus != TgtSwitch)
	{
	  // 锛侊紒锛侊紒锛佽�?�椾慨鏀规�?�闂存埑
	  posPredictTgtSwitchPeriod_ms = get_timestamp_func_() - posPredictTgtSwitchTick_ms;
	  posPredictTgtSwitchTick_ms = get_timestamp_func_();
	}

	ChassisEstReset(tempEarthFrame, targetTheta);
	TgtMotionEst_Reset(tempEarthFrame);
  }

  count++;
}

void GimbalAimModel::TgtMotionEst_Reset(double* new_position)
{
  for (uint8_t i = 0; i < 6; i++)
  {
	if (i < 3)
	{
	  posPredictVelocity[i] = 0;
	  posPredictAccel[i] = 0;
	}
	xHat(1) = 0;
	xHat(3) = 0;
	xHat(5) = 0;
	FilteredValue(1) = 0;
	FilteredValue(3) = 0;
	FilteredValue(5) = 0;
  }
  posPredictHorizontalDistanceDot = 0;
  P = initP;

  if (new_position != NULL)
  {
	xHat(0) = new_position[0];
	xHat(2) = new_position[1];
	xHat(4) = new_position[2];
	FilteredValue(0) = new_position[0];
	FilteredValue(2) = new_position[1];
	FilteredValue(4) = new_position[2];
	posPredictHorizontalDistance = sqrt(new_position[0] * new_position[0] + new_position[1] * new_position[1]);

	/*
	 * 00 01 02
	 * 10 11 12
	 * 20 21 22
	 */

	P(0, 0) = R(0, 0);
	P(0, 2) = R(0, 1);
	P(0, 4) = R(0, 2);
	P(2, 0) = R(1, 0);
	P(2, 2) = R(1, 1);
	P(2, 4) = R(1, 2);
	P(4, 0) = R(2, 0);
	P(4, 2) = R(2, 1);
	P(4, 4) = R(2, 2);
  }
}

double floatConstrain(double Value, double minValue, double maxValue)
{
  if (Value < minValue)
	return minValue;
  else if (Value > maxValue)
	return maxValue;
  else
	return Value;
}

void GimbalAimModel::EstUpdate(double dt, const double earth_frame[3], const double earthVel[3],
							   const bool is_only_process)
{
  double horizontalDistance = 0;	 // 姘村钩璺濈
  double horizontalDistanceDot = 0;	 // 姘村钩璺濈鐨勭Н�??
  static double bodyFrame[3] = { 0 };
  static double sigmaQSq[3] = { 0 };
  static double angle[3] = { 0 };
  uint32_t lastSwitchCount = 0;
  uint8_t isCurrentArmor = 0;

  targetTheta = atan2(earthVel[1], earthVel[0]);

  if (isSpinning)
  {
	z_s << earth_frame[0], earth_frame[1], targetTheta;
	/*
	 * 00 01  02 03  04 05
	 * 10 11  12 13  14 15
	 *
	 * 20 21  22 23  24 25
	 * 30 31  32 33  34 35
	 *
	 * 40 41  42 43  44 45
	 * 50 51  52 53  54 55
	 */
	/*
	*00 01  02 03  04 05  06 07
	*10 11  12 13  14 15  16 17

	*20 21  22 23  24 25  26 27
	*30 31  32 33  34 35  36 37

	*40 41  42 43  44 45  46 47
	*50 51  52 53  54 55  56 57

	*60 61  62 63  64 65  66 67
	*70 71  72 73  74 75  76 77
	*/
	F_s(0, 1) = dt;
	F_s(2, 3) = dt;
	F_s(4, 5) = dt;

	if (armorNum == 3)
	  spinningSigmaQ[2] = 0.05;
	else
	  spinningSigmaQ[2] = 50.0;

	for (Eigen::Index i = 0; i < 3; i++)
	{
	  if (i < 3)
	  {
		Q_s(2 * i, 2 * i) = spinningSigmaQ[i] * dt * dt * dt / 3;
		Q_s(2 * i, 2 * i + 1) = spinningSigmaQ[i] * dt * dt / 2;
		Q_s(2 * i + 1, 2 * i) = spinningSigmaQ[i] * dt * dt / 2;
		Q_s(2 * i + 1, 2 * i + 1) = spinningSigmaQ[i] * dt;
	  }
	}
	Q_s(6, 6) = spinningSigmaQ[3] * dt;
	Q_s(7, 7) = spinningSigmaQ[3] * dt;

	FilteredValue_s = KalmanFilterUpdate(z_s, is_only_process);
	posPredictCenter[0] = FilteredValue_s(0);
	posPredictCenter[1] = FilteredValue_s(2);
	posPredictTheta = FilteredValue_s(4);
	posPredictCenterVel[0] = FilteredValue_s(1);
	posPredictCenterVel[1] = FilteredValue_s(3);
	posPredictThetaDot = FilteredValue_s(5);
	if (switchCount % 2 == 0)
	  posPredictR = FilteredValue_s(6);
	else
	  posPredictR = FilteredValue_s(7);
	if (posPredictR < 0.01 || posPredictR > 0.6)
	{
	  ChassisEstReset(earth_frame, targetTheta);
	}
	posPredictR = floatConstrain(posPredictR, 0.15, 0.4);
	double currentYaw = AngleProcess(posPredictTheta, targetTheta, armorNum);
	posPredictPosition[0] = posPredictCenter[0] - posPredictR * cos(currentYaw);
	posPredictPosition[1] = posPredictCenter[1] - posPredictR * sin(currentYaw);
	posPredictPosition[2] = posPredictPosition[2] * posPredictHeightLPF / (posPredictHeightLPF + dt) +
							earth_frame[2] * dt / (posPredictHeightLPF + dt);
	if (lastSwitchCount != switchCount)
	  posPredictDeltaHeight = posPredictTgtHeight - earth_frame[2];
	posPredictTgtHeight = posPredictPosition[2];
	for (uint8_t i = 0; i < armorNum; i++)
	{
	  spinningPosPredictArmorYaw[i] = StdRadian(currentYaw + i * 2 * M_PI / armorNum);
	  if (armorNum == 4)
	  {
		spinningPosPredictArmorHeight[i] = posPredictPosition[2] + (isCurrentArmor ? 0 : posPredictDeltaHeight);
		isCurrentArmor = 1 - isCurrentArmor;
	  }
	  else
		spinningPosPredictArmorHeight[i] = posPredictPosition[2];
	}

	horizontalDistance =
		sqrt(posPredictPosition[0] * posPredictPosition[0] + posPredictPosition[1] * posPredictPosition[1]);
	if (posPredictHorizontalDistance < 1e-5f)
	  posPredictHorizontalDistance = 1e-5f;
	posPredictHorizontalDistance =
		horizontalDistance * dt / (posPredictHorizontalDistanceLPF + dt) +
		posPredictHorizontalDistance * posPredictHorizontalDistanceLPF / (posPredictHorizontalDistanceLPF + dt);

	lastSwitchCount = switchCount;
  }
  else
  {
	z << earth_frame[0], earth_frame[1], earth_frame[2];

	F(0, 1) = dt;
	F(2, 3) = dt;
	F(4, 5) = dt;
	for (Eigen::Index i = 0; i < 3; i++)
	{
	  /*Q(2 * i, 2 * i) = dt * dt * dt * dt / 3 * sigmaQ[i] * sigmaQ[i];
	  Q(2 * i, 2 * i + 1) = dt * dt / 2 * sigmaQ[i] * sigmaQ[i];
	  Q(2 * i + 1, 2 * i) = dt * dt / 2 * sigmaQ[i] * sigmaQ[i];
	  Q(2 * i + 1, 2 * i + 1) = dt * sigmaQ[i] * sigmaQ[i];*/
	  Q(2 * i, 2 * i) = dt * dt * dt * dt / 4 * sigmaQ[i] * sigmaQ[i];
	  Q(2 * i, 2 * i + 1) = dt * dt * dt / 2 * sigmaQ[i] * sigmaQ[i];
	  Q(2 * i + 1, 2 * i) = dt * dt * dt / 2 * sigmaQ[i] * sigmaQ[i];
	  Q(2 * i + 1, 2 * i + 1) = dt * dt * sigmaQ[i] * sigmaQ[i];
	}
	KalmanFilterUpdate(z, is_only_process);
	for (Eigen::Index i = 0; i < x_size; i++)
	{
	  if (!std::isnormal(xHat(i)))
	  {
		xHat(i) = 0;
	  }
	  if (!std::isnormal(FilteredValue(i)))
		FilteredValue(i) = 0;
	}
	/*
	 * 0
	 * 1
	 *
	 * 2
	 * 3
	 *
	 * 4
	 * 5
	 */
	for (Eigen::Index i = 0; i < 3; i++)
	{
	  posPredictAccel[i] = (FilteredValue(2 * i + 1) - posPredictVelocity[i]) / (posPredictAccLPF + dt) +
						   posPredictAccel[i] * posPredictAccLPF / (posPredictAccLPF + dt);
	  posPredictVelocity[i] = FilteredValue(2 * i + 1);
	  posPredictPosition[i] = FilteredValue(2 * i);
	}
	posPredictXOYVelocity =
		sqrt(posPredictVelocity[0] * posPredictVelocity[0] + posPredictVelocity[1] * posPredictVelocity[1]);
	posPredictDistance =
		sqrt(posPredictPosition[0] * posPredictPosition[0] + posPredictPosition[1] * posPredictPosition[1] +
			 posPredictPosition[2] * posPredictPosition[2]);
	horizontalDistance =
		sqrt(posPredictPosition[0] * posPredictPosition[0] + posPredictPosition[1] * posPredictPosition[1]);
	if (horizontalDistance < 1e-5)
	  horizontalDistance = 1e-5;
	posPredictHorizontalDistance =
		horizontalDistance * dt / (posPredictHorizontalDistanceLPF + dt) +
		posPredictHorizontalDistance * posPredictHorizontalDistanceLPF / (posPredictHorizontalDistanceLPF + dt);
	horizontalDistanceDot = posPredictPosition[0] * posPredictVelocity[0] / posPredictHorizontalDistance +
							posPredictPosition[1] * posPredictVelocity[1] / posPredictHorizontalDistance;
	posPredictHorizontalDistanceDot = horizontalDistanceDot * dt / (posPredictHorizontalDistanceDotLPF + dt) +
									  posPredictHorizontalDistanceDot * posPredictHorizontalDistanceDotLPF /
										  (posPredictHorizontalDistanceDotLPF + dt);
	posPredictTgtHeight = posPredictPosition[2];
	posPredictTgtHeightDot = posPredictVelocity[2];
  }
}

void GimbalAimModel::MeasurementUpdate_kf(const Eigen::MatrixXd& z_data, const bool is_only_process)
{
  // if (true == is_only_process)
  // 	return;
  if (z_data(0) == 0.0)
	return;
  if (isSpinning)
  {
	z_s = z_data;
  }
  else
	z = z_data;
}

void GimbalAimModel::xHatMinusUpdate_kf()
{
  if (isSpinning)
	xHatMinus_s = F_s * xHat_s;	 // + B_s * u_s;
  else
	xHatMinus = F * xHat;  // +B * u;
}

void GimbalAimModel::ChassisEstReset(const double* earthframe, const double theta)
{
  static double DEFAULT_RADIUS = 0.25;
  static Eigen::VectorXd tempM = Eigen::VectorXd::Zero(8);
  tempM << (earthframe[0] + DEFAULT_RADIUS * cos(theta)), 0, (earthframe[1] + DEFAULT_RADIUS * sin(theta)), 0, theta, 0,
	  DEFAULT_RADIUS, DEFAULT_RADIUS;
  switchCount = 0;
  P_s = spinningInitP;
  PMinus_s = spinningInitP;
  R_s << 0.005, 0, 0, 0, 0.0001, 0, 0, 0, 0.01;
  if (earthframe != NULL)
  {
	xHat_s = tempM;
	tempM;
  }
  else
  {
	xHat_s(0) = 0;
	xHat_s(2) = 0;
	xHat_s(4) = 0;
	xHat_s(6) = DEFAULT_RADIUS;
	xHat_s(7) = DEFAULT_RADIUS;
	FilteredValue_s(0) = 0;
	FilteredValue_s(2) = 0;
	FilteredValue_s(4) = 0;
	FilteredValue_s(6) = DEFAULT_RADIUS;
	FilteredValue_s(7) = DEFAULT_RADIUS;
  }
}
void GimbalAimModel::PMinusUpdate_kf()
{
  if (isSpinning)
  {
	if (!skipPminusUpdate[1])
	{
		PMinus_s = F_s * P_s * F_s.transpose() + Q_s;
	}
  }
  else
  {
	if (!skipPminusUpdate[0])
	{
	  PMinus = F * P * F.transpose() + Q;
	}
  }
}

void GimbalAimModel::KUpdate_kf()
{
  if (isSpinning)
  {
	if (!skipSetK[1])
	{
	  K_s = (PMinus_s * H_s.transpose()) * (H_s * PMinus_s * H_s.transpose() + R_s).inverse();
	}
  }
  else
  {
	if (!skipSetK[0])
	{
	  K = (PMinus * H.transpose()) * (H * PMinus * H.transpose() + R).inverse();
	}
  }
}

void GimbalAimModel::xHatUpdate_kf()
{
  if (isSpinning)
  {
	if (!skipXhatUpdate[1])
	{
	  xHat_s = xHatMinus_s + K_s * (z_s - H_s * xHatMinus_s);
	}
  }
  else
  {
	if (!skipXhatUpdate[0])
	{
	  xHat = xHatMinus + K * (z - H * xHatMinus);
	}
  }
}

void GimbalAimModel::PUpdate_kf()
{
  if (isSpinning)
  {
	if (!skipPUpdate[1])
	{
	  P_s = PMinus_s - K_s * H_s * PMinus_s;
	}
  }
  else
  {
	if (!skipPUpdate[0])
	{
	  P = PMinus - K * H * PMinus;
	}
  }
}

void GimbalAimModel::TempRUpdate_kf()
{
  /*
   * 00 01 02
   * 10 11 12
   * 20 21 22
   */
  static Eigen::Matrix3d tempR = Eigen::Matrix3d::Zero();
  static double chisquare = 0, lastArmorYaw = 0;
  uint8_t time_ok = 0;	//!!!!!!璁板緱娣诲�?�鏃堕棿鎴冲垽鏂?
  static uint32_t switchTimeStamp = 0;
  double tempArmorYaw = 0;
  double rTemp = 0;

  if (isSpinning)
  {
	/*
	*00 01  02 03  04 05  06 07
	*10 11  12 13  14 15  16 17

	*20 21  22 23  24 25  26 27
	*30 31  32 33  34 35  36 37

	*40 41  42 43  44 45  46 47
	*50 51  52 53  54 55  56 57

	*60 61  62 63  64 65  66 67
	*70 71  72 73  74 75  76 77
	*/
	for (Eigen::Index i = 0; i < 8; i++)
	{
	  if (PMinus_s(i, i) > spinningInitP(i, i))
		PMinus_s(i, i) = spinningInitP(i, i);
	}
	if (xHatMinus_s(4) > M_PI)
	  xHatMinus_s(4) -= 2 * M_PI;
	if (xHatMinus_s(4) < -M_PI)
	  xHatMinus_s(4) += 2 * M_PI;
	if (measurementValidNum != 0 || useAutoAdjustment == 0)
	{
	  R_s = Cbn * Ccb * Rc * Ccb.transpose() * Cbn.transpose();
	  R_s(0, 0) = R(0, 0);
	  R_s(0, 1) = R(0, 1);
	  R_s(0, 2) = R(1, 0);
	  R_s(1, 0) = R(1, 1);
	  R_s(2, 2) = sigmaSqYaw;

	  H_s = Eigen::MatrixXd::Zero(3, 8);
	  chisquare = StdRadian(z_s(2) - lastArmorYaw) * StdRadian(z_s(2) - lastArmorYaw);

	  if (armorNum == NORMAL_4)
	  {
		if (chisquare > 0.9 && chisquare < 3 && get_timestamp_func_() - switchTimeStamp > 80)
		{
		  switchCount += 1;
		  //!!!!!!璁板緱娣诲�?�鏃堕棿�??
		  switchTimeStamp = get_timestamp_func_();
		}
	  }
	  else
		switchCount = 0;
	  tempArmorYaw = AngleProcess(xHatMinus_s(4), z_s(2), armorNum);
	  /*
	   * 00 01  02 03  04 05  06 07
	   * 10 11  12 13  14 15  16 17
	   * 20 21  22 23  24 25  26 27
	   */
	  H_s(0, 0) = 1;
	  H_s(1, 2) = 1;
	  H_s(2, 4) = 1;
	  if (switchCount % 2 == 0)
	  {
		rTemp = xHatMinus_s(6);
		H_s(0, 4) = rTemp * sin(tempArmorYaw);
		H_s(1, 4) = -rTemp * cos(tempArmorYaw);
		H_s(0, 6) = -cos(tempArmorYaw);
		H_s(1, 6) = -sin(tempArmorYaw);
	  }
	  else
	  {
		rTemp = xHatMinus_s(7);
		H_s(0, 4) = rTemp * sin(tempArmorYaw);
		H_s(1, 4) = -rTemp * cos(tempArmorYaw);
		H_s(0, 7) = -cos(tempArmorYaw);
		H_s(1, 7) = -sin(tempArmorYaw);
	  }
	  lastArmorYaw = z_s(2);
	}
  }
  else
  {
	if (PMinus(0, 0) > initP(0, 0))
	  PMinus(0, 0) = initP(0, 0);
	if (PMinus(2, 2) > initP(2, 2))
	  PMinus(2, 2) = initP(2, 2);
	if (PMinus(4, 4) > initP(4, 4))
	  PMinus(4, 4) = initP(4, 4);

	if (measurementValidNum != 0 || useAutoAdjustment == 0)
	{
	  R = Cbn * Ccb * Rc * Ccb.transpose() * Cbn.transpose();
	}
  }
}

void GimbalAimModel::TempHUpdate_kf()
{
  measurementValidNum = 0;
  for (Eigen::Index i = 0; i < 3; i++)
  {
	if (z(i) != 0)
	  measurementValidNum++;
  }
  if (!isSpinning)
  {
	H(0, 0) = 1;
	H(1, 2) = 1;
	H(2, 4) = 1;
  }
}

Eigen::MatrixXd GimbalAimModel::KalmanFilterUpdate(const Eigen::MatrixXd& z_data, const bool is_only_process)
{
  z = Eigen::Vector3d::Zero();
  z_s = Eigen::Vector3d::Zero();
  H = Eigen::MatrixXd::Zero(3, 6);
  R = Eigen::MatrixXd::Zero(3, 3);
  MeasurementUpdate_kf(z_data, is_only_process);
  xHatMinusUpdate_kf();
  PMinusUpdate_kf();
  TempHUpdate_kf();
  R << 0.005, 0, 0, 0, 0.005, 0, 0, 0, 0.005;
  TempRUpdate_kf();

  if (measurementValidNum != 0 || useAutoAdjustment == 0)
  {
	KUpdate_kf();
	ChiSquareTest();
	xHatUpdate_kf();
	PUpdate_kf();
  }
  else
  {
	xHat = xHatMinus;
	P = PMinus;
  }
  if (isSpinning)
  {
	FilteredValue_s = xHat_s;
	return FilteredValue_s;
  }
  else
  {
	FilteredValue = xHat;
	return FilteredValue;
  }
}
}  // namespace rm