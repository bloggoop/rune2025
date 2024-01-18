// // C++
// #include <memory>
// #include <string>
// #include <thread>
// #include <vector>

// #include <opencv2/opencv.hpp>

// // ROS
// #include <rclcpp/rclcpp.hpp>
// #include <rclcpp/logging.hpp>
// #include <sensor_msgs/msg/image.hpp>
// #include <sensor_msgs/msg/camera_info.hpp>
// #include <image_transport/image_transport.hpp>
// #include <camera_info_manager/camera_info_manager.hpp>

// #include "MvCameraControl.h"  //HK api
// // #include "ROSCam.hpp"

// class HKCam : public rclcpp::Node
// {
// public:
//   using setRes = rcl_interfaces::msg::SetParametersResult;
//   explicit HKCam(const rclcpp::NodeOptions& options);
//   ~HKCam();
//   void openCam(const std::string& camAcSn)
//   {
//     RCLCPP_INFO(this->get_logger(), "Openning HK Camera!");
//     MV_CC_DEVICE_INFO_LIST stDeviceList;
//     memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
//     nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &stDeviceList);
//     if (nRet != MV_OK)
//     {
//       RCLCPP_ERROR(this->get_logger(), "HK ERROR: Enumerate Failed, State = %d", nRet);
//     }
//     int iCameraCounts = stDeviceList.nDeviceNum;
//     if (iCameraCounts == 0)  // 没有连接设备
//     {
//       RCLCPP_ERROR(this->get_logger(), "HK ERROR: No camera found!");
//       return;
//     }
//     RCLCPP_INFO(this->get_logger(), "HK SDK: Found camera count = %d", iCameraCounts);
//     int nowCamIdx = 0;
//     while (nowCamIdx < iCameraCounts && nowCamIdx < 10)
//     {
//       const MV_USB3_DEVICE_INFO& spInfo = stDeviceList.pDeviceInfo[nowCamIdx]->SpecialInfo.stUsb3VInfo;
//       const std::string cameraAcSn = (const char*)spInfo.chSerialNumber;
//       if (cameraAcSn == camAcSn)
//         break;
//       nowCamIdx++;
//     }
//     if (nowCamIdx >= iCameraCounts || nowCamIdx >= 10)
//     {
//       RCLCPP_ERROR(this->get_logger(), "HK ERROR: No corresponding AcSn found!");
//       return;
//     }
//     nRet = MV_CC_CreateHandle(
//         &hCamera, stDeviceList.pDeviceInfo[nowCamIdx]);  // 相机初始化。初始化成功后，才能调用任何其他相机相关的操作接口
//     if (nRet != MV_OK)
//     {
//       RCLCPP_ERROR(this->get_logger(), "HK ERROR: Create Handle Failed!");
//       return;
//     }
//     nRet = MV_CC_OpenDevice(hCamera);  // connect with the camera
//     if (nRet != MV_OK)
//     {
//       RCLCPP_ERROR(this->get_logger(), "HK ERROR: Open Device Failed!");
//       return;
//     }

//     // 获得相机的特性描述结构体。该结构体中包含了相机可设置的各种参数的范围信息。决定了相关函数的参数
//     nRet = MV_CC_GetIntValue(hCamera, "Width", &stTempIntVal);
//     camWidth = stTempIntVal.nCurValue;
//     nRet = MV_CC_GetIntValue(hCamera, "Height", &stTempIntVal);
//     camHeight = stTempIntVal.nCurValue;

//     MV_CC_SetEnumValue(hCamera, "PixelFormat", 0x01080009);  // 0x01080009 for BayerRG8
//     MV_CC_SetEnumValue(hCamera, "ADCBitDepth", 0);           // 0 for Bits_8, 3 for Bits_12

//     MV_CC_SetFloatValue(hCamera, "AcquisitionFrameRate",
//                         240);  // this seems to be unuseful, becauseof the operations above
//     MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_OFF);  // 设置触发模式为off

//     MV_CC_SetEnumValue(hCamera, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
//     MV_CC_SetEnumValue(hCamera, "ExposureMode", MV_EXPOSURE_MODE_TIMED);
//     double expo = this->get_parameter(EXPOSURE_NAME).as_double();
//     MV_CC_SetFloatValue(hCamera, "ExposureTime", expo);

//     MV_CC_SetEnumValue(hCamera, "GainAuto", MV_GAIN_MODE_OFF);
//     double gain = this->get_parameter(GAIN_NAME).as_double();
//     MV_CC_SetFloatValue(hCamera, "Gain", gain);
//     // "Gamma";

//     MV_CC_StartGrabbing(hCamera);  // 开始取流
//     memset(&payLoadSize, 0, sizeof(MVCC_INTVALUE));
//     MV_CC_GetIntValue(hCamera, "PayloadSize", &payLoadSize);
//     // MV_CC_SetGrabStrategy(hCamera, MV_GrabStrategy_LatestImagesOnly);
//   }
//   void captureFunc()
//   {
//     MV_FRAME_OUT_INFO_EX sFrameInfo;  // 帧信息
//     MV_FRAME_OUT stOutFrame;
//     int failCount = 0;
//     MV_CC_PIXEL_CONVERT_PARAM stConvertParam;
//     int imgCount = 0;

//     while (rclcpp::ok())
//     {
//       memset(&stConvertParam, 0, sizeof(MV_CC_PIXEL_CONVERT_PARAM));
//       nRet = MV_CC_GetImageBuffer(hCamera, &stOutFrame, 200);

//       if (nRet == MV_OK)
//       {
//         sFrameInfo = stOutFrame.stFrameInfo;
//         // 从上到下依次是：图像宽，图像高，输入数据缓存，输入数据大小，源像素格式，
//         // 目标像素格式，输出数据缓存，提供的输出缓冲区大小
//         // Top to bottom are：image width, image height, input data buffer, input data size, source pixel format,
//         // destination pixel format, output data buffer, provided output buffer size
//         stConvertParam.nWidth = sFrameInfo.nWidth;
//         stConvertParam.nHeight = sFrameInfo.nHeight;
//         stConvertParam.pSrcData = stOutFrame.pBufAddr;
//         stConvertParam.nSrcDataLen = sFrameInfo.nFrameLen;
//         stConvertParam.enSrcPixelType = sFrameInfo.enPixelType;
//         stConvertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
//         stConvertParam.pDstBuffer = image_msg_.data.data();
//         stConvertParam.nDstBufferSize = sFrameInfo.nWidth * sFrameInfo.nHeight * 3;
//         nRet = MV_CC_ConvertPixelType(hCamera, &stConvertParam);

//         camera_info_msg_.header.stamp = image_msg_.header.stamp = this->now();
//         image_msg_.height = sFrameInfo.nHeight;
//         image_msg_.width = sFrameInfo.nWidth;
//         image_msg_.step = sFrameInfo.nWidth * 3;
//         // image_msg_.data.resize(sFrameInfo.nWidth * sFrameInfo.nHeight * 3);

//         camera_pub_.publish(image_msg_, camera_info_msg_);
//         // cv::Mat mdlb(cv::Size(sFrameInfo.nWidth, sFrameInfo.nHeight), CV_8UC3, image_msg_.data.data());
//         // cv::imshow("shit", mdlb);
//         // cv::waitKey(1);
//         imgCount++;
//         if (imgCount % 240 == 0)
//           RCLCPP_INFO(this->get_logger(), "HK SDK: Publish %d imgs", imgCount);

//         failCount = 0;
//       }
//       else
//       {
//         RCLCPP_WARN(this->get_logger(), "HK WARN: Failed to get image buffer, status = %d", nRet);
//         failCount++;
//       }

//       if (NULL != stOutFrame.pBufAddr)
//         MV_CC_FreeImageBuffer(hCamera, &stOutFrame);

//       if (failCount > 5)
//       {
//         RCLCPP_FATAL(this->get_logger(), "HK ERROR: Failed to get image buffer, exit!");
//         rclcpp::shutdown();
//       }
//     }
//   }
//   setRes setExpo(const double expo)
//   {
//     rcl_interfaces::msg::SetParametersResult result;
//     result.successful = true;
//     int status = MV_CC_SetFloatValue(hCamera, "ExposureTime", expo);
//     if (MV_OK != status)
//     {
//       result.successful = false;
//       result.reason = "Failed to set exposure time, status = " + std::to_string(status);
//     }
//     return result;
//   }
//   setRes setGain(const double gain)
//   {
//     rcl_interfaces::msg::SetParametersResult result;
//     result.successful = true;
//     int status = MV_CC_SetFloatValue(hCamera, "Gain", gain);
//     if (MV_OK != status)
//     {
//       result.successful = false;
//       result.reason = "Failed to set gain, status = " + std::to_string(status);
//     }
//     return result;
//   }
//   void closeCam()
//   {
//     if (hCamera != nullptr)
//     {
//       MV_CC_StopGrabbing(hCamera);
//       MV_CC_CloseDevice(hCamera);
//       MV_CC_DestroyHandle(hCamera);
//       hCamera = nullptr;
//     }
//     RCLCPP_INFO(this->get_logger(), "HK SDK: Handle Destoried.");
//   }
//   const std::string EXPOSURE_NAME = "exposure_time";
//   const std::string GAIN_NAME = "gain";
//   const std::string INFO_NAME = "camera_info_file";
//   const std::string ACSN_NAME = "camera_acsn";
//   const std::string NAMESPACE_NAME = "camera_namespace";
//   const std::string IMAGE_TOPIC = "/capture";

//   // explicit HKCam(const rclcpp::NodeOptions& options, const std::string& name = "ros_camera");
//   // ~HKCam();

// protected:
//   // using setRes = rcl_interfaces::msg::SetParametersResult;
//   void declareParams();
//   void readCamInfo();
//   setRes parametersCallback(const std::vector<rclcpp::Parameter>& parameters);

//   // virtual void openCam(const std::string& camAcSn);
//   // virtual void captureFunc();
//   // virtual setRes setExpo(const double expo);
//   // virtual setRes setGain(const double gain);
//   // virtual void closeCam();

// private:
//   void* hCamera;     // 设备句柄
//   int nRet = MV_OK;  // 返回状态
//   int camWidth, camHeight;
//   MVCC_INTVALUE stTempIntVal;
//   MVCC_INTVALUE payLoadSize;

//   // int camHeight;
//   // int camWidth;

//   std::string camera_acsn_;
//   std::string camera_namespace_;
//   int fail_count_ = 0;
//   std::thread capture_thread_;
//   sensor_msgs::msg::Image image_msg_;
//   sensor_msgs::msg::CameraInfo camera_info_msg_;
//   image_transport::CameraPublisher camera_pub_;

//   std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;

//   OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
// };
// HKCam::HKCam(const rclcpp::NodeOptions& options) : Node("hk_camera", options)
// {
//   RCLCPP_INFO(this->get_logger(), "Openning Camera...");
//   declareParams();
//   camera_acsn_ = this->get_parameter(ACSN_NAME).as_string();
//   camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_acsn_);
//   camera_namespace_ = this->get_parameter(NAMESPACE_NAME).as_string();
//   readCamInfo();
//   openCam(camera_acsn_);

//   bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", false);
//   auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
//   camera_pub_ = image_transport::create_camera_publisher(this, camera_namespace_ + IMAGE_TOPIC, qos);

//   image_msg_.data.resize(camWidth * camHeight * 3);
//   image_msg_.header.frame_id = "camera_optical_frame";
//   image_msg_.encoding = "bgr8";

//   params_callback_handle_ =
//       this->add_on_set_parameters_callback(std::bind(&HKCam::parametersCallback, this, std::placeholders::_1));
//   capture_thread_ = std::thread(&HKCam::captureFunc, this);
// }
// HKCam::~HKCam()
// {
//   if (capture_thread_.joinable())
//     capture_thread_.join();

//   closeCam();
//   RCLCPP_INFO(this->get_logger(), "Camera %s destoried.", camera_acsn_.c_str());
// }
// void HKCam::declareParams()
// {
//   rcl_interfaces::msg::ParameterDescriptor param_desc;
//   param_desc.integer_range.resize(1);
//   param_desc.integer_range[0].step = 1;

//   // Exposure time
//   param_desc.description = "Exposure time in microseconds";
//   param_desc.integer_range[0].from_value = 0;
//   param_desc.integer_range[0].to_value = 40000;
//   double exposure_time = this->declare_parameter<double>(EXPOSURE_NAME, 2000.0);
//   RCLCPP_INFO(this->get_logger(), "Exposure time: %f", exposure_time);

//   // Gain
//   param_desc.description = "Gain";
//   param_desc.integer_range[0].from_value = 0;
//   param_desc.integer_range[0].to_value = 1000;
//   double gain = this->declare_parameter<double>(GAIN_NAME, 8.0);
//   RCLCPP_INFO(this->get_logger(), "Gain: %f", gain);

//   // CameraAcSn
//   std::string acsn = this->declare_parameter(ACSN_NAME, "null");
//   RCLCPP_INFO(this->get_logger(), "Camera AcSn: %s", acsn.c_str());

//   // CameraInfo
//   std::string info = this->declare_parameter(INFO_NAME, "null");
//   RCLCPP_INFO(this->get_logger(), "Camera Info: %s", info.c_str());

//   // CameraTopic
//   std::string topic = this->declare_parameter(NAMESPACE_NAME, "null");
//   RCLCPP_INFO(this->get_logger(), "Camera Topic: %s", topic.c_str());
// }
// void HKCam::readCamInfo()
// {
//   auto info_url_ = this->get_parameter(INFO_NAME).as_string();
//   if (camera_info_manager_->validateURL(info_url_))
//   {
//     camera_info_manager_->loadCameraInfo(info_url_);
//     camera_info_msg_ = camera_info_manager_->getCameraInfo();
//   }
//   else
//   {
//     RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", info_url_.c_str());
//   }
// }
// HKCam::setRes HKCam::parametersCallback(const std::vector<rclcpp::Parameter>& parameters)
// {
//   std::string paramName;
//   for (const auto& param : parameters)
//   {
//     paramName = param.get_name();
//     if (paramName == EXPOSURE_NAME)
//       return setExpo(param.as_double());
//     if (paramName == GAIN_NAME)
//       return setGain(param.as_double());
//   }
//   rcl_interfaces::msg::SetParametersResult result;
//   result.successful = false;
//   result.reason = "Unknown parameter: " + paramName;
//   return result;
// }

// // #include "rclcpp_components/register_node_macro.hpp"
// // // Register the component with class_loader.
// // // This acts as a sort of entry point, allowing the component to be discoverable when its library
// // // is being loaded into a running process.
// // RCLCPP_COMPONENTS_REGISTER_NODE(HKCam)