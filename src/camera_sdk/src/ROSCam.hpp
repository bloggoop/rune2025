// C++
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>

// ROS
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/logging.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <image_transport/image_transport.hpp>
#include <camera_info_manager/camera_info_manager.hpp>

#include "MvCameraControl.h"  //HK api

namespace rmCamera
{

class CamResult
{
public:
  CamResult(const std::string& what = "") : exp(what)
  {
  }
  bool ok()
  {
    if (exp == "")
      return true;
    return false;
  }
  std::string what()
  {
    return exp;
  }
  void set(const std::string& what)
  {
    exp = what;
  }
private:
  std::string exp;
};

class Camera
{
public:
  virtual ~Camera(){};
  virtual std::vector<std::string> sdkList() = 0;
  virtual CamResult open(const std::string& camAcSn) = 0;
  virtual CamResult close() = 0;
  virtual CamResult uninit() = 0;
  virtual CamResult grab(unsigned char* frameBuf, rclcpp::Time &timeStamp, rclcpp::Node *h) = 0;
  virtual CamResult setExpo(const double &expo_us) = 0;
  virtual CamResult setGain(const double &gain_db) = 0;
  int camHeight = 0;
  int camWidth = 0;
  std::string cameraAcSn;

private:
};

class HKCam : public Camera
{
public:
  ~HKCam();
  std::vector<std::string> sdkList() override;
  CamResult open(const std::string& camAcSn) override;
  CamResult close() override;
  CamResult uninit() override;
  CamResult grab(unsigned char* frameBuf, rclcpp::Time &timeStamp, rclcpp::Node *h) override;
  CamResult setExpo(const double &expo_us) override;
  CamResult setGain(const double &gain_db) override;
private:
  void* hCamera = nullptr;     // 设备句柄
  int nRet = MV_OK;  // 返回状态
  MVCC_INTVALUE stTempIntVal;
  MVCC_INTVALUE payLoadSize;
  MV_FRAME_OUT_INFO_EX sFrameInfo;  // 帧信息
  MV_FRAME_OUT stOutFrame;
  MV_CC_PIXEL_CONVERT_PARAM stConvertParam;
};

Camera* chooseCamera(const std::string& cameraType);

}  // namespace rmCamera