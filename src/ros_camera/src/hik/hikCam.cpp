// C++
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <atomic>

// OpenCV
#include <opencv2/opencv.hpp>

// ROS
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/logging.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <image_transport/image_transport.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

//HK api
#include "MvCameraControl.h"

namespace Pname
{
// Parameters' Name
const std::string exposure = "exposure_time";
const std::string gain = "gain";
const std::string acsn = "camera_acsn";
const std::string prefix = "camera_namespace";
const std::string strategy = "use_sensor_data_qos";
const std::string fps = "fps";

const bool output = true;

// about topic
const std::string topic = "/capture";
}

void checkFail(const uint64 nRet, const std::string &funcName)
{
  if(nRet != MV_OK)
  {
    char ss[100];
    sprintf(ss, "%#012lX", nRet);
    rclcpp::shutdown();
    throw std::runtime_error("HK Error at " + funcName + " : " + ss);
  }
}

namespace rmCamera
{
class HKCam : public rclcpp::Node
{
public:

using SetRes = rcl_interfaces::msg::SetParametersResult;
using CamInfoManager = camera_info_manager::CameraInfoManager;
// using TimeP = std::chrono::_V2::system_clock::time_point;
using TimeP = rclcpp::Time;
explicit HKCam(const rclcpp::NodeOptions& options);
~HKCam();

private:

// common
int height_;
int width_;
double fps_;
int fail_count_ = 0;
std::deque<TimeP> time_que_;
std::string pkg_path_;
std::string info_url_;
std::string camera_acsn_;
std::string camera_namespace_;
sensor_msgs::msg::Image img_;
std::atomic<bool> end_ = false;

sensor_msgs::msg::CameraInfo camera_info_msg_;
image_transport::CameraPublisher camera_pub_;
std::shared_ptr<CamInfoManager> camera_info_manager_;
OnSetParametersCallbackHandle::SharedPtr 
  params_callback_handle_;
rclcpp::TimerBase::SharedPtr triggerTimer, bufferTimer;
std::thread pubThread;
rmw_qos_profile_t qos;

SetRes parametersCallback(const std::vector<rclcpp::Parameter>& parameters);
void declareParams();
void readCamInfo(const std::string &file);
void pubFunc();


// camera
uint64 nRet = MV_OK;  // 返回状态
void* hCamera = nullptr; // 设备句柄
double expo_us;
double gain_db;
MVCC_INTVALUE temp_int_;
MV_FRAME_OUT_INFO_EX frame_info_;  // 帧信息
MV_FRAME_OUT out_frame_;
MV_CC_PIXEL_CONVERT_PARAM convertParam;
void openCamera();
void listCamera();
void captureFunc();
SetRes setExpo(const double expo_us);
SetRes setGain(const double gain_db);
void generateTrigger();
void getImageBuffer();
};

HKCam::HKCam(const rclcpp::NodeOptions& options):
  Node("hk_camera", options)
{
  RCLCPP_INFO(this->get_logger(), "Openning HK Camera.");
  pkg_path_ = ament_index_cpp::get_package_share_directory("ros_camera");
  declareParams();
  listCamera();
  readCamInfo(info_url_);
  openCamera();

  camera_pub_ = image_transport::create_camera_publisher(
    this, camera_namespace_ + Pname::topic, qos);

  img_.data.resize(height_ * width_ * 3);
  img_.header.frame_id = "camera";
  img_.header.stamp.nanosec = 0;
  img_.encoding = "bgr8";

  params_callback_handle_ =
    this->add_on_set_parameters_callback(
      std::bind(&HKCam::parametersCallback, this, std::placeholders::_1));
  
  int64 triggerGap = (1.0e9/fps_);
  int64 bufferGap = (1.0e9/(fps_*2));
  triggerTimer = this->create_wall_timer(
      std::chrono::nanoseconds(triggerGap),
      std::bind(&HKCam::generateTrigger, this));
  bufferTimer = this->create_wall_timer(
      std::chrono::nanoseconds(bufferGap),
      std::bind(&HKCam::getImageBuffer, this));
}

void HKCam::generateTrigger()
{
  static std::chrono::_V2::system_clock::time_point lastT;
  auto nowT = std::chrono::high_resolution_clock::now();
  double targetGap = (1.0e9/fps_);
  if((nowT-lastT).count() < targetGap*0.8) return ;
  if((nowT-lastT).count() < expo_us*1e3) return ;
  lastT = nowT;

  nRet = MV_CC_SetCommandValue(hCamera, "TriggerSoftware");
  checkFail(nRet, "generateTrigger");
  time_que_.push_back(this->now());
}

void HKCam::getImageBuffer()
{
  static time_t pret = time(NULL);
  static int tmpCnt = 0;
  static int imgCnt = 0;
  static double timeGap;
  static uint32_t cnt = 0;

  MV_CC_GetValidImageNum(hCamera, &cnt);

  // // debug
  // if(cnt>=2)
  // {
  //   RCLCPP_INFO(this->get_logger(), "now cnt %d", cnt);
  // }
  // for(auto it=time_que_.begin();it!=time_que_.end();++it)
  // {
  //   RCLCPP_INFO(this->get_logger(), "now que %.2f", 
  //     (*it).nanoseconds());
  // }

  while(cnt > 0)
  {
    /*
    经测试, GetImageBuffer 并不会占用数据的传输时间(8位深*1440*1080=1.5M, 传输约3ms)
    传入等待时间只是单纯的查看是否有可用缓存, 如果有可用缓存会立即返回
    GetImageBuffer在有图的时候只会占用非常少的时间用来查询
    */
    nRet = MV_CC_GetImageBuffer(hCamera, &out_frame_, 2);
    if(nRet == MV_OK)
    {
      cnt--;
      fail_count_ = 0;
      frame_info_ = out_frame_.stFrameInfo;

      timeGap = (frame_info_.nHostTimeStamp*1e6 - time_que_.front().nanoseconds())/1.0e6;
      while(timeGap >= 12.5+expo_us/1.0e-3)
      {
        RCLCPP_INFO(this->get_logger(), "timeGap %.2fms, way to big.", timeGap);
        time_que_.pop_front();
        timeGap = (frame_info_.nHostTimeStamp*1e6 - time_que_.front().nanoseconds())/1.0e6;
      }

      convertParam.nWidth = width_;
      convertParam.nHeight = height_;
      convertParam.pSrcData = out_frame_.pBufAddr;
      convertParam.nSrcDataLen = frame_info_.nFrameLen;
      convertParam.enSrcPixelType = frame_info_.enPixelType;
      convertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
      convertParam.pDstBuffer = img_.data.data();
      convertParam.nDstBufferSize = frame_info_.nWidth * frame_info_.nHeight * 3;
      /*
      在保证图像已经传输完成的情况下, 占用时间的大头变为
      ConvertPixelType 和 FreeImageBuffer, 这两个一般一起用
      占用时间从4ms到7ms不等
      */
      MV_CC_ConvertPixelType(hCamera, &convertParam);
      img_.header.stamp = time_que_.front() + rclcpp::nanoseconds(int64(expo_us*0.5*1e3));
      time_que_.pop_front();
      MV_CC_FreeImageBuffer(hCamera, &out_frame_);
      
      camera_info_msg_.height = img_.height = height_;
      camera_info_msg_.width = img_.width = width_;
      img_.step = img_.width * 3;
      /*
      发布耗时一般来看非常少, <0.5ms
      */
      camera_pub_.publish(img_, camera_info_msg_);

      if(Pname::output)
      {
        imgCnt++;
        tmpCnt++;
        time_t nowt = time(NULL);
        if(nowt-pret >= 4)
        {
          RCLCPP_INFO(this->get_logger(), "Collected %d, Current FPS %.1f", 
              imgCnt, tmpCnt/double(nowt-pret));
          pret = nowt;  
          tmpCnt = 0;  
        }
      }

    }
    else 
    {
      fail_count_++;
      MV_CC_StopGrabbing(hCamera);
      if(fail_count_ % 5 == 0)
        RCLCPP_WARN(this->get_logger(), "Fail Get Buffer %#012lX.", nRet);
      if(fail_count_ >= 15)
        checkFail(nRet, "MV_CC_GetImageBuffer");
      MV_CC_StartGrabbing(hCamera);
    }
  }
}

void HKCam::openCamera()
{
  MV_CC_DEVICE_INFO_LIST deviceList;
  memset(&deviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
  nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &deviceList);
  checkFail(nRet, "MV_CC_EnumDevices");

  int camCnt = deviceList.nDeviceNum;
  if(camCnt == 0)  // 没有连接设备
  {
    RCLCPP_ERROR(this->get_logger(), "HK no device found.");
    rclcpp::shutdown();
  }
    // throw std::runtime_error("HK no device found.");

  int nowCamIdx = 0;
  while (nowCamIdx < camCnt)
  {
    const MV_USB3_DEVICE_INFO& spInfo = deviceList.pDeviceInfo[nowCamIdx]->SpecialInfo.stUsb3VInfo;
    const std::string acsn = (const char*)spInfo.chSerialNumber;
    if(acsn == camera_acsn_) break;
    nowCamIdx++;
  }

  if(nowCamIdx >= camCnt)
    throw std::runtime_error("HK ERROR: No corresponding AcSn found!");
  
  // 相机初始化。初始化成功后，才能调用任何其他相机相关的操作接口
  nRet = MV_CC_CreateHandle(&hCamera, deviceList.pDeviceInfo[nowCamIdx]);  
  checkFail(nRet, "MV_CC_CreateHandle");
  nRet = MV_CC_OpenDevice(hCamera);  // connect with the camera
  checkFail(nRet, "MV_CC_OpenDevice");

  // 获得相机的特性描述结构体。该结构体中包含了相机可设置的各种参数的范围信息。
  // 决定了相关函数的参数
  MV_CC_GetIntValue(hCamera, "Width", &temp_int_);
  width_ = temp_int_.nCurValue;
  MV_CC_GetIntValue(hCamera, "Height", &temp_int_);
  height_ = temp_int_.nCurValue;

  // 0x01080009 for BayerRG8
  MV_CC_SetEnumValue(hCamera, "PixelFormat", 0x01080009); 
  // 0 for Bits_8, 3 for Bits_12
  MV_CC_SetEnumValue(hCamera, "ADCBitDepth", 0);

  // // this seems to be unuseful, becauseof the operations above
  // MV_CC_SetFloatValue(hCamera, "AcquisitionFrameRate", 240); 

  // // 设置触发模式为off
  // MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_OFF);  
  // // 设置触发模式为on, 软触发
  MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_ON);
  MV_CC_SetEnumValue(hCamera, "TriggerSource", MV_TRIGGER_SOURCE_SOFTWARE);

  MV_CC_SetEnumValue(hCamera, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  MV_CC_SetEnumValue(hCamera, "ExposureMode", MV_EXPOSURE_MODE_TIMED);
  setExpo(expo_us);
  
  MV_CC_SetEnumValue(hCamera, "GainAuto", MV_GAIN_MODE_OFF);

  setGain(gain_db);

  // 需要设置设备图像缓存大小, 因为软触发的异步取图会有图像堆积
  MV_CC_SetImageNodeNum(hCamera, 3);
  // "Gamma"; // TODO

  // 开始取流
  MV_CC_StartGrabbing(hCamera);  
  MV_CC_SetGrabStrategy(hCamera, MV_GrabStrategy_OneByOne);
}

HKCam::SetRes HKCam::setExpo(const double expo_us)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  if(expo_us*fps_*0.9 >= 1e6) return result;
  nRet = MV_CC_SetFloatValue(hCamera, "ExposureTime", expo_us);
  checkFail(nRet, "setExpo");
  result.successful = true;
  this->expo_us = expo_us;
  return result;
}
HKCam::SetRes HKCam::setGain(const double gain_db)
{
  
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  nRet = MV_CC_SetFloatValue(hCamera, "Gain", gain_db);
  checkFail(nRet, "setGain");
  result.successful = true;
  this->gain_db = gain_db;
  return result;
}
void HKCam::declareParams()
{
  // Exposure time
  expo_us = this->declare_parameter<double>(Pname::exposure, 2000.0);
  RCLCPP_INFO(this->get_logger(), "Exposure time: %f", expo_us);
  
  // Gain
  gain_db = this->declare_parameter<double>(Pname::gain, 8.0);
  RCLCPP_INFO(this->get_logger(), "Gain: %f", gain_db);
  
  // CameraAcSn
  camera_acsn_ = this->declare_parameter(Pname::acsn, "null");
  RCLCPP_INFO(this->get_logger(), "Camera AcSn: %s", camera_acsn_.c_str());

  // CameraPrefix
  camera_namespace_ = this->declare_parameter(Pname::prefix, "null");
  RCLCPP_INFO(this->get_logger(), "Camera Prefix: %s", camera_namespace_.c_str());

  // CameraType
  std::string type = this->declare_parameter("Camera Type", "HK");
  RCLCPP_INFO(this->get_logger(), "Camera Type: %s", type.c_str());

  // FPS
  fps_ = this->declare_parameter<double>(Pname::fps, 200.0);
  RCLCPP_INFO(this->get_logger(), "FPS: %f", fps_);

  // transport strategy
  bool use_sensor_data_qos = 
    this->declare_parameter("use_sensor_data_qos", false);
  qos = use_sensor_data_qos ? 
    rmw_qos_profile_sensor_data : 
    rmw_qos_profile_default;

  info_url_ = "file://" + pkg_path_ + "/camera_matrix/hik/" + camera_acsn_ + ".yaml";
}

HKCam::~HKCam()
{
  if(hCamera != nullptr)
  {
    MV_CC_StopGrabbing(hCamera);
    MV_CC_CloseDevice(hCamera);
    MV_CC_DestroyHandle(hCamera);
    hCamera = nullptr;
  }
}

HKCam::SetRes HKCam::parametersCallback(
  const std::vector<rclcpp::Parameter>& parameters)
{
  std::string paramName;
  for (const auto& param : parameters)
  {
    paramName = param.get_name();
    if (paramName == Pname::exposure)
      return setExpo(param.as_double());
    if (paramName == Pname::gain)
      return setGain(param.as_double());
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  result.reason = "Unknown parameter: " + paramName;
  return result;
}

void HKCam::readCamInfo(const std::string &file)
{
  if(camera_info_manager_.get() == nullptr)
  {
    camera_info_manager_ = 
      std::make_shared<CamInfoManager>(this, camera_acsn_);
  }
  if (camera_info_manager_->validateURL(file))
  {
    camera_info_manager_->loadCameraInfo(file);
    camera_info_msg_ = camera_info_manager_->getCameraInfo();
  }
  else
  {
    throw std::runtime_error("Invalid camera info URL: " + file);
  }
}

void HKCam::listCamera()
{
  MV_CC_DEVICE_INFO_LIST deviceList;
  memset(&deviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
  nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &deviceList);
  checkFail(nRet, "MV_CC_EnumDevices");

  int camCnt = deviceList.nDeviceNum;
  std::string totRes = "";

  for (int i=0; i<camCnt; i++)
  {
    const auto& spInfo = deviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo;
    totRes = totRes + ((const char*)spInfo.chSerialNumber);
    totRes = totRes + ", ";
  }
  RCLCPP_INFO(this->get_logger(), "HK Find %d Camera.", camCnt);
  RCLCPP_INFO(this->get_logger(), "HK %s", totRes.c_str());
}
} // namespace rmCamera

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rmCamera::HKCam)

// // C++
// #include <memory>
// #include <string>
// #include <thread>
// #include <vector>
// #include <atomic>

// // OpenCV
// #include <opencv2/opencv.hpp>

// // ROS
// #include <rclcpp/rclcpp.hpp>
// #include <rclcpp/logging.hpp>
// #include <sensor_msgs/msg/image.hpp>
// #include <sensor_msgs/msg/camera_info.hpp>
// #include <image_transport/image_transport.hpp>
// #include <camera_info_manager/camera_info_manager.hpp>
// #include <ament_index_cpp/get_package_share_directory.hpp>

// //HK api
// #include "MvCameraControl.h"

// namespace Pname
// {
// // Parameters' Name
// const std::string exposure = "exposure_time";
// const std::string gain = "gain";
// const std::string acsn = "camera_acsn";
// const std::string prefix = "camera_namespace";
// const std::string strategy = "use_sensor_data_qos";
// const std::string fps = "fps";

// const bool output = true;

// // about topic
// const std::string topic = "/capture";
// }



// namespace rmCamera
// {
// class HKCam : public rclcpp::Node
// {
// public:
//   using SetRes = rcl_interfaces::msg::SetParametersResult;
//   using CamInfoManager = camera_info_manager::CameraInfoManager;
//   using TimeP = rclcpp::Time;
//   explicit HKCam(const rclcpp::NodeOptions& options);
//   ~HKCam();

// private:
//   //======================= common ============================

//   int height_;
//   int width_;
//   double fps_;
//   int fail_count_ = 0;
//   bool inited_ = false;
//   std::atomic<bool> end_ = false;
//   std::string info_url_;
//   std::string pkg_path_;
//   std::string camera_acsn_;
//   std::string camera_namespace_;
//   sensor_msgs::msg::Image img_;
//   sensor_msgs::msg::CameraInfo camera_info_msg_;
//   image_transport::CameraPublisher camera_pub_;
//   std::shared_ptr<CamInfoManager> camera_info_manager_;
//   OnSetParametersCallbackHandle::SharedPtr 
//     params_callback_handle_;
//   std::thread catpure_thread_;
//   rmw_qos_profile_t qos;

//   SetRes parametersCallback(const std::vector<rclcpp::Parameter>& parameters);
//   void declareParams();

//   //===========================================================


//   //======================= camera ============================

//   // time_dif_ = rclcpp::Time - deviceTimeStamp
//   rclcpp::Duration time_dif_ = rclcpp::Duration(0, 0); 
//   uint64 nRet = MV_OK;  // 返回状态
//   void* hCamera = nullptr; // 设备句柄
//   double expo_us;
//   double gain_db;
//   MVCC_INTVALUE temp_int_;
//   MVCC_INTVALUE_EX temp_long_;
//   MV_FRAME_OUT_INFO_EX frame_info_;  // 帧信息
//   MV_FRAME_OUT out_frame_;
//   MV_CC_PIXEL_CONVERT_PARAM convertParam;
//   void captureFunc();
//   SetRes setExpo(const double expo_us);
//   SetRes setGain(const double gain_db);

// #define checkFail(nRet, funcName)                   \
//   if(nRet != MV_OK)                                 \
//   {                                                 \
//     RCLCPP_ERROR(this->get_logger(),                \
//       "HK Error at %s: %#012lX",                    \
//       funcName, nRet);                              \
//     if(inited_)                                     \
//     {                                               \
//       throw std::runtime_error("HK Runtime Error.");\
//     }                                               \
//     else                                            \
//     {                                               \
//       return ;                                      \
//     }                                               \
//   }

//   //===========================================================
// };

// HKCam::HKCam(const rclcpp::NodeOptions& options):
//   Node("hk_camera", options)
// {
  
//   RCLCPP_INFO(this->get_logger(), "Openning HK Camera.");
//   pkg_path_ = ament_index_cpp::get_package_share_directory("ros_camera");
//   declareParams(); // noexcept

//   //====================== list cameras =======================
//   {
//     MV_CC_DEVICE_INFO_LIST deviceList;
//     memset(&deviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
//     nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &deviceList);
//     checkFail(nRet, "MV_CC_EnumDevices");
//     int camCnt = deviceList.nDeviceNum;
//     std::string totRes = "";
//     for (int i=0; i<camCnt; i++)
//     {
//       const auto& spInfo = deviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo;
//       totRes = totRes + "(" + ((const char*)spInfo.chSerialNumber) + ")";
//       totRes = totRes + ", ";
//     }
//     RCLCPP_INFO(this->get_logger(), "HK Find %d Camera: %s", 
//       camCnt, totRes.c_str());
//   }
//   //===========================================================


//   //=================== read Camera Info ======================
//   {
//     if(camera_info_manager_.get() == nullptr)
//     {
//       camera_info_manager_ = 
//         std::make_shared<CamInfoManager>(this, camera_acsn_);
//     }
//     if (camera_info_manager_->validateURL(info_url_))
//     {
//       camera_info_manager_->loadCameraInfo(info_url_);
//       camera_info_msg_ = camera_info_manager_->getCameraInfo();
//     }
//     else
//     {
//       RCLCPP_ERROR(this->get_logger(), 
//         "Invalid camera info URL: %s", 
//         info_url_.c_str());
//       return ;
//     }
//   }
//   //===========================================================


//   //====================== open camera ========================
//   {
//     MV_CC_DEVICE_INFO_LIST deviceList;
//     memset(&deviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
//     nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &deviceList);
//     checkFail(nRet, "MV_CC_EnumDevices");

//     int camCnt = deviceList.nDeviceNum;
//     if(camCnt == 0)  // 没有连接设备
//     {
//       RCLCPP_ERROR(this->get_logger(), 
//         "HK no device found!");
//       return ;
//     }

//     int nowCamIdx = 0;
//     while (nowCamIdx < camCnt)
//     {
//       const MV_USB3_DEVICE_INFO& spInfo = deviceList.pDeviceInfo[nowCamIdx]->SpecialInfo.stUsb3VInfo;
//       const std::string acsn = (const char*)spInfo.chSerialNumber;
//       if(acsn == camera_acsn_) break;
//       nowCamIdx++;
//     }

//     if(nowCamIdx >= camCnt)
//     {
//       RCLCPP_ERROR(this->get_logger(), 
//         "HK ERROR: No corresponding AcSn found!");
//       return ;
//     }
    
//     // 相机初始化。初始化成功后，才能调用任何其他相机相关的操作接口
//     nRet = MV_CC_CreateHandle(&hCamera, deviceList.pDeviceInfo[nowCamIdx]);  
//     checkFail(nRet, "MV_CC_CreateHandle");
//     nRet = MV_CC_OpenDevice(hCamera);  // connect with the camera
//     checkFail(nRet, "MV_CC_OpenDevice");

//     // 获得相机的特性描述结构体。该结构体中包含了相机可设置的各种参数的范围信息。
//     // 决定了相关函数的参数
//     MV_CC_GetIntValue(hCamera, "Width", &temp_int_);
//     width_ = temp_int_.nCurValue;
//     MV_CC_GetIntValue(hCamera, "Height", &temp_int_);
//     height_ = temp_int_.nCurValue;

//     // 0x01080009 for BayerRG8
//     MV_CC_SetEnumValue(hCamera, "PixelFormat", 0x01080009); 
//     // 0 for Bits_8, 3 for Bits_12
//     MV_CC_SetEnumValue(hCamera, "ADCBitDepth", 0);

//     // // this seems to be unuseful, becauseof the operations above
//     // MV_CC_SetFloatValue(hCamera, "AcquisitionFrameRate", 240); 

//     // 设置触发模式为off
//     MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_OFF);  
//     // // 设置触发模式为on, 软触发
//     // MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_ON);
//     // MV_CC_SetEnumValue(hCamera, "TriggerSource", MV_TRIGGER_SOURCE_SOFTWARE);

//     MV_CC_SetEnumValue(hCamera, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
//     MV_CC_SetEnumValue(hCamera, "ExposureMode", MV_EXPOSURE_MODE_TIMED);
//     setExpo(expo_us);
    
//     MV_CC_SetEnumValue(hCamera, "GainAuto", MV_GAIN_MODE_OFF);
//     setGain(gain_db);

//     // 需要设置设备图像缓存大小, 因为软触发的异步取图会有图像堆积
//     MV_CC_SetImageNodeNum(hCamera, 1);
//     // "Gamma";

//     TimeP nowt = this->now();
//     MV_CC_SetCommandValue(hCamera, "DeviceTimestampLatch");
//     // this would return in time(10 ns).
//     // shit hik
//     MV_CC_GetIntValueEx(hCamera, "DeviceTimestamp", &temp_long_);
//     time_dif_ = nowt - rclcpp::Time(temp_long_.nCurValue*10, RCL_ROS_TIME);
//     RCLCPP_INFO(this->get_logger(), "time_dif_ %.3f", 
//       time_dif_.nanoseconds()/1.0e9);

//     // 开始取流
//     MV_CC_StartGrabbing(hCamera);  
//     MV_CC_SetGrabStrategy(hCamera, MV_GrabStrategy_LatestImagesOnly);
//   }
//   //===========================================================
//   inited_ = true;

//   camera_pub_ = image_transport::create_camera_publisher(
//     this, camera_namespace_ + Pname::topic, qos);

//   img_.data.resize(height_ * width_ * 3);
//   img_.header.frame_id = "camera";
//   img_.header.stamp.nanosec = 0;
//   img_.encoding = "bgr8";

//   params_callback_handle_ =
//     this->add_on_set_parameters_callback(
//       std::bind(&HKCam::parametersCallback, this, std::placeholders::_1));
  
//   catpure_thread_ = std::thread(&HKCam::captureFunc, this);
// }
// void HKCam::captureFunc()
// {
//   static time_t pret = time(NULL);
//   static int tmpCnt = 0;
//   static int imgCnt = 0;

//   while(rclcpp::ok())
//   {
//     /*
//     经测试, GetImageBuffer 并不会占用数据的传输时间(8位深*1440*1080=1.5M, 传输约3ms)
//     传入等待时间只是单纯的查看是否有可用缓存, 如果有可用缓存会立即返回
//     GetImageBuffer在有图的时候只会占用非常少的时间用来查询
//     */
//     nRet = MV_CC_GetImageBuffer(hCamera, &out_frame_, 200);
//     if(nRet == MV_OK)
//     {
//       fail_count_ = 0;
//       frame_info_ = out_frame_.stFrameInfo;
//       //海康的时间戳单位是10ns, 史!
//       int64 capTime_ = 
//         (int64(frame_info_.nDevTimeStampHigh)<<32l) 
//           | int64(frame_info_.nDevTimeStampLow);
      
//       TimeP capTime = rclcpp::Time(capTime_*10, RCL_ROS_TIME) + time_dif_;
      
//       convertParam.nWidth = width_;
//       convertParam.nHeight = height_;
//       convertParam.pSrcData = out_frame_.pBufAddr;
//       convertParam.nSrcDataLen = frame_info_.nFrameLen;
//       convertParam.enSrcPixelType = frame_info_.enPixelType;
//       convertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
//       convertParam.pDstBuffer = img_.data.data();
//       convertParam.nDstBufferSize = frame_info_.nWidth * frame_info_.nHeight * 3;
//       /*
//       在保证图像已经传输完成的情况下, 占用时间的大头变为
//       ConvertPixelType 和 FreeImageBuffer, 这两个一般一起用
//       占用时间从4ms到7ms不等
//       */
//       MV_CC_ConvertPixelType(hCamera, &convertParam);
//       MV_CC_FreeImageBuffer(hCamera, &out_frame_);

//       img_.header.stamp = capTime + rclcpp::Duration(0, expo_us*1000/2);
//       // RCLCPP_INFO(this->get_logger(), "captime_ %.3f", capTime_*10/1.0e9);
//       // RCLCPP_INFO(this->get_logger(), "this cap %.3f", capTime.nanoseconds()/1.0e9);

//       camera_info_msg_.height = img_.height = height_;
//       camera_info_msg_.width = img_.width = width_;
//       img_.step = img_.width * 3;
//       /*
//       发布耗时一般来看非常少, <0.5ms
//       */
//       camera_pub_.publish(img_, camera_info_msg_);

//       if(Pname::output)
//       {
//         imgCnt++;
//         tmpCnt++;
//         time_t nowt = time(NULL);
//         if(nowt-pret >= 4)
//         {
//           RCLCPP_INFO(this->get_logger(), "Collected %d, Current FPS %.1f", 
//               imgCnt, tmpCnt/double(nowt-pret));
//           pret = nowt;  
//           tmpCnt = 0;  
//         }
//       }
//     }
//     else 
//     {
//       fail_count_++;
//       MV_CC_StopGrabbing(hCamera);
//       if(fail_count_ % 5 == 0)
//       {
//         RCLCPP_WARN(this->get_logger(), "Fail Get Buffer %#012lX.", nRet);
//       }
//       if(fail_count_ >= 15)
//       {
//         checkFail(nRet, "MV_CC_GetImageBuffer");
//       }
//       MV_CC_StartGrabbing(hCamera);
//     }
//   }
// }

// HKCam::SetRes HKCam::setExpo(const double expo_us)
// {
//   rcl_interfaces::msg::SetParametersResult result;
//   result.successful = false;
//   nRet = MV_CC_SetFloatValue(hCamera, "ExposureTime", expo_us);
//   result.successful = true;
//   this->expo_us = expo_us;
//   return result;
// }

// HKCam::SetRes HKCam::setGain(const double gain_db)
// {
//   rcl_interfaces::msg::SetParametersResult result;
//   result.successful = false;
//   nRet = MV_CC_SetFloatValue(hCamera, "Gain", gain_db);
//   result.successful = true;
//   this->gain_db = gain_db;
//   return result;
// }

// void HKCam::declareParams()
// {
//   // Exposure time
//   expo_us = this->declare_parameter<double>(Pname::exposure, 2000.0);
//   RCLCPP_INFO(this->get_logger(), "Target Exposure time: %f", expo_us);
  
//   // Gain
//   gain_db = this->declare_parameter<double>(Pname::gain, 8.0);
//   RCLCPP_INFO(this->get_logger(), "Target Gain: %f", gain_db);
  
//   // CameraAcSn
//   camera_acsn_ = this->declare_parameter(Pname::acsn, "null");
//   RCLCPP_INFO(this->get_logger(), "Target Camera AcSn: (%s)", camera_acsn_.c_str());

//   // CameraPrefix
//   camera_namespace_ = this->declare_parameter(Pname::prefix, "null");
//   RCLCPP_INFO(this->get_logger(), "Camera Prefix: %s", camera_namespace_.c_str());

//   // CameraType
//   std::string type = this->declare_parameter("Camera Type", "HK");
//   RCLCPP_INFO(this->get_logger(), "Camera Type: %s", type.c_str());

//   // FPS
//   fps_ = this->declare_parameter<double>(Pname::fps, 200.0);
//   RCLCPP_INFO(this->get_logger(), "FPS: %f", fps_);

//   // transport strategy
//   bool use_sensor_data_qos = 
//     this->declare_parameter("use_sensor_data_qos", false);
//   qos = use_sensor_data_qos ? 
//     rmw_qos_profile_sensor_data : 
//     rmw_qos_profile_default;

//   info_url_ = "file://" + pkg_path_ + "/camera_matrix/hik/" + camera_acsn_ + ".yaml";
// }

// HKCam::~HKCam()
// {
//   if(catpure_thread_.joinable())
//   {
//     catpure_thread_.join();
//   }
//   if(hCamera != nullptr)
//   {
//     MV_CC_StopGrabbing(hCamera);
//     MV_CC_CloseDevice(hCamera);
//     MV_CC_DestroyHandle(hCamera);
//     hCamera = nullptr;
//   }
// }

// HKCam::SetRes HKCam::parametersCallback(
//   const std::vector<rclcpp::Parameter>& parameters)
// {
//   std::string paramName;
//   for (const auto& param : parameters)
//   {
//     paramName = param.get_name();
//     if (paramName == Pname::exposure)
//       return setExpo(param.as_double());
//     if (paramName == Pname::gain)
//       return setGain(param.as_double());
//   }
//   rcl_interfaces::msg::SetParametersResult result;
//   result.successful = false;
//   result.reason = "Unknown parameter: " + paramName;
//   return result;
// }

// } // namespace rmCamera

// #include "rclcpp_components/register_node_macro.hpp"
// // Register the component with class_loader.
// // This acts as a sort of entry point, allowing the component to be discoverable when its library
// // is being loaded into a running process.
// RCLCPP_COMPONENTS_REGISTER_NODE(rmCamera::HKCam)