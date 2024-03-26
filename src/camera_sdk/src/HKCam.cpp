#include "ROSCam.hpp"

namespace rmCamera
{
HKCam::~HKCam()
{
  close();
}
std::vector<std::string> HKCam::sdkList()
{
  std::vector<std::string> res;

  MV_CC_DEVICE_INFO_LIST stDeviceList;
  memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
  nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &stDeviceList);
  if (nRet != MV_OK)
    return res;
  int iCameraCounts = stDeviceList.nDeviceNum;
  if (iCameraCounts == 0)  // 没有连接设备
    return res;

  for (int i = 0; i < iCameraCounts; i++)
  {
    const auto& spInfo = stDeviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo;
    res.emplace_back((const char*)spInfo.chSerialNumber);
  }
  return res;
}
CamResult HKCam::open(const std::string& camAcSn)
{
  MV_CC_DEVICE_INFO_LIST stDeviceList;
  memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
  nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &stDeviceList);
  if (nRet != MV_OK)
    return CamResult("HK ERROR: Enumerate Failed, " + std::to_string(nRet));
  int iCameraCounts = stDeviceList.nDeviceNum;
  if (iCameraCounts == 0)  // 没有连接设备
    return CamResult("HK ERROR: No camera found!");

  int nowCamIdx = 0;
  while (nowCamIdx < iCameraCounts && nowCamIdx < 10)
  {
    const MV_USB3_DEVICE_INFO& spInfo = stDeviceList.pDeviceInfo[nowCamIdx]->SpecialInfo.stUsb3VInfo;
    const std::string cameraAcSn = (const char*)spInfo.chSerialNumber;
    if (cameraAcSn == camAcSn)
      break;
    nowCamIdx++;
  }
  if (nowCamIdx >= iCameraCounts || nowCamIdx >= 10)
    return CamResult("HK ERROR: No corresponding AcSn found!");

  nRet = MV_CC_CreateHandle(
    &hCamera, stDeviceList.pDeviceInfo[nowCamIdx]);  // 相机初始化。初始化成功后，才能调用任何其他相机相关的操作接口
  if (nRet != MV_OK)
    return CamResult("HK ERROR: Create Handle Failed!");
  nRet = MV_CC_OpenDevice(hCamera);  // connect with the camera
  if (nRet != MV_OK)
    return CamResult("HK ERROR: Open Device Failed!");

  // 获得相机的特性描述结构体。该结构体中包含了相机可设置的各种参数的范围信息。决定了相关函数的参数
  nRet = MV_CC_GetIntValue(hCamera, "Width", &stTempIntVal);
  camWidth = stTempIntVal.nCurValue;
  nRet = MV_CC_GetIntValue(hCamera, "Height", &stTempIntVal);
  camHeight = stTempIntVal.nCurValue;

  MV_CC_SetEnumValue(hCamera, "PixelFormat", 0x01080009);  // 0x01080009 for BayerRG8
  MV_CC_SetEnumValue(hCamera, "ADCBitDepth", 0);           // 0 for Bits_8, 3 for Bits_12

  MV_CC_SetFloatValue(hCamera, "AcquisitionFrameRate", 240);  // this seems to be unuseful, becauseof the operations above
  // MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_OFF);  // 设置触发模式为off
  MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_ON);
  MV_CC_SetEnumValue(hCamera, "TriggerSource", MV_TRIGGER_SOURCE_SOFTWARE);

  MV_CC_SetEnumValue(hCamera, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  MV_CC_SetEnumValue(hCamera, "ExposureMode", MV_EXPOSURE_MODE_TIMED);
  // // will be set in RosCamera
  // double expo = this->get_parameter(EXPOSURE_NAME).as_double();
  // MV_CC_SetFloatValue(hCamera, "ExposureTime", expo);

  MV_CC_SetEnumValue(hCamera, "GainAuto", MV_GAIN_MODE_OFF);
  // // will be set in RosCamera
  // double gain = this->get_parameter(GAIN_NAME).as_double();
  // MV_CC_SetFloatValue(hCamera, "Gain", gain);

  // "Gamma"; // TODO

  MV_CC_StartGrabbing(hCamera);  // 开始取流
  memset(&payLoadSize, 0, sizeof(MVCC_INTVALUE));
  MV_CC_GetIntValue(hCamera, "PayloadSize", &payLoadSize);
  // MV_CC_SetGrabStrategy(hCamera, MV_GrabStrategy_LatestImagesOnly);
  return CamResult();
}
CamResult HKCam::close()
{
  std::cout<<"HK destroy called"<<std::endl;
  if (hCamera != nullptr)
  {
    MV_CC_StopGrabbing(hCamera);
    MV_CC_CloseDevice(hCamera);
    MV_CC_DestroyHandle(hCamera);
    hCamera = nullptr;
  }
  return CamResult();
}
CamResult HKCam::uninit()
{
  return CamResult();
}
CamResult HKCam::grab(unsigned char* frameBuf, rclcpp::Time &timeStamp, rclcpp::Node *h)
{
  memset(&stConvertParam, 0, sizeof(MV_CC_PIXEL_CONVERT_PARAM));
  MV_CC_SetCommandValue(hCamera, "TriggerSoftware");
  auto t1 = std::chrono::high_resolution_clock::now();
  nRet = MV_CC_GetImageBuffer(hCamera, &stOutFrame, 50);
  CamResult res;
  if (nRet == MV_OK)
  {
    sFrameInfo = stOutFrame.stFrameInfo;
    // timeStamp = rclcpp::Time(sFrameInfo.nHostTimeStamp*int64(1e6));
    timeStamp = rclcpp::Time(t1.time_since_epoch().count());
    
    // RCLCPP_INFO(h->get_logger(), "trig %.3f shitt %ld", t1.time_since_epoch().count()/1.0e6, sFrameInfo.nHostTimeStamp);
    
    // 从上到下依次是：图像宽，图像高，输入数据缓存，输入数据大小，源像素格式，
    // 目标像素格式，输出数据缓存，提供的输出缓冲区大小
    // Top to bottom are：image width, image height, input data buffer, input data size, source pixel format,
    // destination pixel format, output data buffer, provided output buffer size
    stConvertParam.nWidth = sFrameInfo.nWidth;
    stConvertParam.nHeight = sFrameInfo.nHeight;
    stConvertParam.pSrcData = stOutFrame.pBufAddr;
    stConvertParam.nSrcDataLen = sFrameInfo.nFrameLen;
    stConvertParam.enSrcPixelType = sFrameInfo.enPixelType;
    stConvertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
    stConvertParam.pDstBuffer = frameBuf;
    stConvertParam.nDstBufferSize = sFrameInfo.nWidth * sFrameInfo.nHeight * 3;
    camWidth = sFrameInfo.nWidth;
    camHeight = sFrameInfo.nHeight;
    nRet = MV_CC_ConvertPixelType(hCamera, &stConvertParam);
    MV_CC_FreeImageBuffer(hCamera, &stOutFrame);
  }
  else
  {
    res.set("HK Error At GetImageBuffer(), " + std::to_string(nRet));
    MV_CC_StopGrabbing(hCamera);
    MV_CC_StartGrabbing(hCamera);
  }
  return res;
}
CamResult HKCam::setExpo(const double& expo_us)
{
  int status = MV_CC_SetFloatValue(hCamera, "ExposureTime", expo_us);
  if (MV_OK != status)
    return CamResult("HK Error At SetExpo(), " + std::to_string(status));
  return CamResult();
}
CamResult HKCam::setGain(const double& gain_db)
{
  int status = MV_CC_SetFloatValue(hCamera, "Gain", gain_db);
  if (MV_OK != status)
    return CamResult("HK Error At SetGain(), " + std::to_string(status));
  return CamResult();
}

}  // namespace rmCamera