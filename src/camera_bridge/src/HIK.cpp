#include "camera_bridge/HIK.hpp"
#include <limits>
#include <thread>

namespace CameraBridge
{
HIK::HIK(const rclcpp::NodeOptions& options)
: Node("HIK_Base", options)
{
  RCLCPP_INFO(get_logger(), "HIK Camera Node start...");

  declareParams();
  checkParams();

  RCLCPP_INFO(get_logger(), "Start to list cameras...");

  const int nRet = MV_CC_EnumDevices(MV_USB_DEVICE | MV_GIGE_DEVICE, &device_list_);
  if (nRet != MV_OK)
  {
    RCLCPP_ERROR(get_logger(), "Failed to list cameras: %s", CommonErrorCode_to_Str.at(nRet).c_str());
    exit(100);
  }

  if (device_list_.nDeviceNum == 0)
  {
    RCLCPP_ERROR(get_logger(), "No camera found.");
    exit(101);
  }

  RCLCPP_INFO(get_logger(), "Find %d cameras.", device_list_.nDeviceNum);
  for (unsigned int i = 0; i < device_list_.nDeviceNum; i++)
  {
      RCLCPP_INFO(get_logger(), "[device %d]:\n", i);
      MV_CC_DEVICE_INFO* pDeviceInfo = device_list_.pDeviceInfo[i];
      if (NULL == pDeviceInfo)
      {
        break;
      }
      if (pDeviceInfo->nTLayerType == MV_USB_DEVICE)
      {
        RCLCPP_INFO(get_logger(), "UserDefinedName: %s\n", pDeviceInfo->SpecialInfo.stUsb3VInfo.chUserDefinedName);
        RCLCPP_INFO(get_logger(), "Serial Number: %s\n", pDeviceInfo->SpecialInfo.stUsb3VInfo.chSerialNumber);
        RCLCPP_INFO(get_logger(), "Device Number: %d\n\n", pDeviceInfo->SpecialInfo.stUsb3VInfo.nDeviceNumber);
      }
      else if (pDeviceInfo->nTLayerType == MV_GIGE_DEVICE)
      {
        RCLCPP_INFO(get_logger(), "UserDefinedName: %s\n", pDeviceInfo->SpecialInfo.stGigEInfo.chUserDefinedName);
        RCLCPP_INFO(get_logger(), "Serial Number: %s\n", pDeviceInfo->SpecialInfo.stGigEInfo.chSerialNumber);
        // RCLCPP_INFO(get_logger(), "MAC Address: %s\n\n", pDeviceInfo->SpecialInfo.stGigEInfo.chMacAddress);
      }
      else
      {
        RCLCPP_INFO(get_logger(), "Not support.\n");
      }
  }

  RCLCPP_INFO(get_logger(), "Start to open camera...");
  // TODO: test
  MV_CC_DEVICE_INFO *camera_info = device_list_.pDeviceInfo[0];
  if(MV_CC_IsDeviceAccessible(camera_info, MV_ACCESS_Monitor))
  {
    RCLCPP_INFO(get_logger(), "Read Mode is accessible.");
  }
  else
  {
    RCLCPP_ERROR(get_logger(), "Read Mode is not accessible.");
    exit(100);
  }

  RCLCPP_INFO(get_logger(), "Open camera...");
  openCamera(camera_info);

  RCLCPP_INFO(get_logger(), "Config camera...");
  configCamera(hCamera_);

  RCLCPP_INFO(get_logger(), "Start grabbing...");
  MV_CC_StartGrabbing(hCamera_);
  MV_CC_SetGrabStrategy(hCamera_, MV_GrabStrategy_LatestImagesOnly);

  RCLCPP_INFO(get_logger(), "Start capture loop...");
  // TODO: remove test
  cap_stamp_ = this->now();
  pub_dt_ = this->create_publisher<std_msgs::msg::Float64>("dt", 10);

  catpure_thread_ = std::thread(&HIK::captureLoop, this);
}

void HIK::captureLoop()
{
  while (rclcpp::ok())
  {
    /*
      经测试, GetImageBuffer 并不会占用数据的传输时间(8位深*1440*1080=1.5M, 传输约3ms)
      传入等待时间只是单纯的查看是否有可用缓存, 如果有可用缓存会立即返回
      GetImageBuffer在有图的时候只会占用非常少的时间用来查询
    */
    MV_FRAME_OUT out_frame;

    const auto start = this->now();
    const int nRet = MV_CC_GetImageBuffer(hCamera_, &out_frame, 2000);
    RCLCPP_INFO(get_logger(), "Get image buffer time: %.3f ms", (this->now() - start).seconds() * 1e3);
    if (MV_OK != nRet)
    {
      // RCLCPP_WARN(get_logger(), "Fail Get Buffer");
      continue;
    }

    // RCLCPP_INFO(get_logger(), "Get image buffer success.");

    // TODO: remove test
    const auto dt = this->now() - cap_stamp_;
    cap_stamp_ = this->now();
    std_msgs::msg::Float64 dt_msg;
    dt_msg.data = dt.seconds();
    pub_dt_->publish(dt_msg);


    MV_CC_FreeImageBuffer(hCamera_, &out_frame);
  }
}

void HIK::openCamera(MV_CC_DEVICE_INFO *camera_info)
{
  if (MV_OK != MV_CC_CreateHandle(&hCamera_, camera_info))
  {
    // RCLCPP_ERROR(get_logger(), "Failed to create handle.");
    throw std::runtime_error("Failed to create handle.");
  }
  if (MV_OK != MV_CC_OpenDevice(hCamera_))
  {
    // RCLCPP_ERROR(get_logger(), "Failed to open device.");
    throw std::runtime_error("Failed to open device.");
  }
}

void HIK::configCamera(void *hCamera)
{
  if (!MV_CC_IsDeviceConnected(hCamera))
  {
    // RCLCPP_ERROR(get_logger(), "Device is not connected.");
    throw std::runtime_error("Device is not connected.");
  }


  // 0x01080009 for BayerRG8
  MV_CC_SetEnumValue(hCamera, "PixelFormat", 0x01080009);
  // 0 for Bits_8, 3 for Bits_12
  MV_CC_SetEnumValue(hCamera, "ADCBitDepth", 0);

  // 设置为连续取图
  MV_CC_SetEnumValue(hCamera, "AcquisitionMode", 2);
  // 打开帧率控制
  MV_CC_SetBoolValue(hCamera, "AcquisitionFrameRateEnable", true);
  // 控制帧率
  const float camera_fps = get_parameter("fps").as_double();
  RCLCPP_INFO(get_logger(), "Set camera fps: %.2f", camera_fps);
  MV_CC_SetFloatValue(hCamera, "AcquisitionFrameRate", camera_fps);

  // MV_CC_SetBoolValue(hCamera, "AcquisitionFrameRateEnable", false);

  // 设置触发模式为off
  MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_OFF);
  // // 设置触发模式为on, 软触发
  // MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_ON);
  // MV_CC_SetEnumValue(hCamera, "TriggerSource", MV_TRIGGER_SOURCE_SOFTWARE);

  MV_CC_SetEnumValue(hCamera, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  MV_CC_SetEnumValue(hCamera, "ExposureMode", MV_EXPOSURE_MODE_TIMED);

  const double expo_us = get_parameter("exposure_time").as_double();
  MV_CC_SetFloatValue(hCamera, "ExposureTime", expo_us);

  MV_CC_SetEnumValue(hCamera, "GainAuto", MV_GAIN_MODE_OFF);

  const double gain_db = get_parameter("gain").as_double();
  MV_CC_SetFloatValue(hCamera, "Gain", gain_db);

  // 需要设置设备图像缓存大小, 因为软触发的异步取图会有图像堆积
  MV_CC_SetImageNodeNum(hCamera, 1);
  // "Gamma";

  MV_CC_SetBayerFilterEnable(hCamera, true);
  // Bayer的插值方法 0-快速 1-均衡 2-最优（默认为最优）
  MV_CC_SetBayerCvtQuality(hCamera, 0);
}

void HIK::declareParams()
{
  try
  {
    declare_parameter("exposure_time", 2000.0);
    declare_parameter("gain", 16.0);
    declare_parameter("camera_acsn", "null");
    declare_parameter("camera_namespace", "null");
    declare_parameter("fps", 160.0);
    declare_parameter("use_sensor_data_qos", false);
  }
  catch(const rclcpp::exceptions::InvalidParameterTypeException& e)
  {
    RCLCPP_ERROR(get_logger(), "Declare Params error: %s", e.what());
    exit(101);
  }
}

void HIK::checkParams()
{
  try
  {
    const std::vector<rclcpp::Parameter> show_params = get_parameters({
      "exposure_time",
      "gain",
      "camera_acsn",
      "camera_namespace",
      "fps",
      "use_sensor_data_qos"});

    std::stringstream ss;
    ss << "Params:\n";
    ss << std::left << std::setw(20) << "Parameter Name" << "Value\n";
    ss << std::string(40, '-') << "\n"; // 打印分隔线
    for (const auto& param : show_params)
    {
      ss << std::left << std::setw(20)
         << param.get_name() 
         << param.value_to_string() << "\n";
    }
    RCLCPP_INFO(get_logger(), "%s", ss.str().c_str());
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException & e)
  {
    RCLCPP_ERROR(get_logger(), "Load Params error: %s", e.what());
    exit(101);
  }
}

HIK::~HIK()
{
  if (catpure_thread_.joinable())
  {
    catpure_thread_.join();
  }
  if (hCamera_ != nullptr)
  {
    MV_CC_StopGrabbing(hCamera_);
    MV_CC_CloseDevice(hCamera_);
    MV_CC_DestroyHandle(hCamera_);
    hCamera_ = nullptr;
  }
}
} // namespace CameraBridge

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(CameraBridge::HIK)
