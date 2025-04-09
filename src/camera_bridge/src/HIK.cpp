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

  // Build ROS2 Components
  const std::string camera_namespace = get_parameter("camera_namespace").as_string();
  const std::string node_name = this->get_name();
  const std::string pub_image_topic = camera_namespace + "/" + node_name + "/image";
  pub_image_ = image_transport::create_camera_publisher(this, pub_image_topic, rclcpp::SensorDataQoS().get_rmw_qos_profile());
  params_callback_handle_ = this->add_on_set_parameters_callback(std::bind(&HIK::parametersCallback, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "Start to enum cameras...");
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

  RCLCPP_DEBUG(get_logger(), "Find %d cameras.", device_list_.nDeviceNum);

  RCLCPP_DEBUG(get_logger(), "Search camera...");
  std::string camera_acsn = get_parameter("camera_acsn").as_string();

  const auto search_result = searchCameraByAscn(device_list_, camera_acsn);
  if (search_result)
  {
    RCLCPP_INFO(get_logger(), "Find Camera: %s", camera_acsn.c_str());
    device_info_ = search_result.value();
  }
  else
  {
    RCLCPP_WARN(get_logger(), "Fail to find camera: %s, use first camera", camera_acsn.c_str());
    device_info_ = *device_list_.pDeviceInfo[0];
    if (MV_USB_DEVICE == device_info_.nTLayerType)
    {
      camera_acsn = reinterpret_cast<const char*>(device_info_.SpecialInfo.stUsb3VInfo.chSerialNumber);
    }
    else if ((MV_GIGE_DEVICE == device_info_.nTLayerType))
    {
      camera_acsn = reinterpret_cast<const char*>(device_info_.SpecialInfo.stGigEInfo.chSerialNumber);
    }
  }
  
  RCLCPP_DEBUG(get_logger(), "Load Camera Params...");
  const auto pkg_path = ament_index_cpp::get_package_share_directory("camera_bridge");
  camera_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(this, camera_acsn);
  const auto camera_info_url = "file://" + pkg_path + "/config/HIK/" + camera_acsn + ".yaml";
  if (camera_info_manager_->validateURL(camera_info_url))
  {
    camera_info_manager_->loadCameraInfo(camera_info_url);
    camera_info_ = std::make_shared<camera_info_manager::CameraInfo>(camera_info_manager_->getCameraInfo());
    camera_info_->header.frame_id = get_name();
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
    exit(101);
  }

  RCLCPP_DEBUG(get_logger(), "Check Control Authority");
  if(MV_CC_IsDeviceAccessible(&device_info_, MV_ACCESS_Control))
  {
    RCLCPP_DEBUG(get_logger(), "Control Mode is accessible.");
  }
  else
  {
    RCLCPP_ERROR(get_logger(), "Control Mode is not accessible.");
    exit(100);
  }

  RCLCPP_DEBUG(get_logger(), "Open camera...");
  openCamera(&hCamera_, &device_info_);

  RCLCPP_DEBUG(get_logger(), "Config camera...");
  configCamera(hCamera_, &device_info_);
  
  is_use_record_ = get_parameter("use_record").as_bool();
  if (is_use_record_)
  {
    configRecord(hCamera_);
  }

  is_use_camera_stamp_ = get_parameter("use_camera_stamp").as_bool();
  if (is_use_camera_stamp_)
  {
    RCLCPP_INFO(get_logger(), "Use camera stamp.");
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Use system time.");
  }

  const bool use_callback = get_parameter("use_callback").as_bool();
  if (use_callback)
  {
    RCLCPP_INFO(get_logger(), "Regist image callback.");
    if (MV_OK != MV_CC_RegisterImageCallBackEx(hCamera_, image_callback_ex_static, this))
    {
      RCLCPP_ERROR(get_logger(), "Fail to Regist image callback.");
      exit(100);
    }
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Start capture loop...");
    catpure_thread_ = std::thread(
      [this](){ while (rclcpp::ok()) { this->capture(); } });
  }

  image_customer_ = std::thread(
      [this](){ while (rclcpp::ok()) { this->image_customer(); } });

  RCLCPP_DEBUG(get_logger(), "Regist exception callback");
  if (MV_OK != MV_CC_RegisterExceptionCallBack(hCamera_, exception_callback_static, this))
  {
    RCLCPP_ERROR(get_logger(), "Fail to Regist exception callback.");
    exit(100);
  }

  RCLCPP_INFO(get_logger(), "Start grabbing...");
  MV_CC_StartGrabbing(hCamera_);
}

void __stdcall HIK::exception_callback(unsigned int nMsgType, void *pUser)
{
  HIK *node = static_cast<HIK*>(pUser);
  RCLCPP_ERROR(node->get_logger(), "Device disconnect!: %s", node->ExceptionErrorCode_to_Str.at(nMsgType).c_str());
  RCLCPP_WARN(node->get_logger(), "Close and Destroy Device");
  if (node->hCamera_ != nullptr)
  {
    MV_CC_StopGrabbing(node->hCamera_);
    MV_CC_CloseDevice(node->hCamera_);
    MV_CC_DestroyHandle(node->hCamera_);
    node->hCamera_ = nullptr;
  }
  exit(100);
}

void __stdcall HIK::image_callback_ex(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser)
{
  HIK *node = static_cast<HIK*>(pUser);

  if (UNLIKELY(nullptr == pData || nullptr == node))
  {
    RCLCPP_ERROR(node->get_logger(), "Callback input null.");
    return;
  }

  Frame frame{};
  frame.stFrameInfo = *pFrameInfo;
  
  frame.pBufAddr = std::make_unique<unsigned char[]>(frame.stFrameInfo.nFrameLen);
  std::copy_n(pData, frame.stFrameInfo.nFrameLen, frame.pBufAddr.get());
  frame_queue_.try_enqueue(std::move(frame));
}

void HIK::image_callback(const Frame& frame)
{
  // ns
  const uint64_t dev_stamp = ((uint64_t)frame.stFrameInfo.nDevTimeStampHigh << 32ull | (uint64_t)frame.stFrameInfo.nDevTimeStampLow) * 10ull;
  const uint64_t host_stamp = frame.stFrameInfo.nHostTimeStamp * 1000000ull;
  uint64_t cap_stamp = host_stamp;

  if (UNLIKELY(is_first_grab_))
  {
    device_to_host_ = host_stamp - dev_stamp;
    last_device_stamp_ = dev_stamp;
    last_cap_stamp_ = host_stamp;
    is_first_grab_ = (false);
    RCLCPP_INFO(get_logger(), "First grab, dev_stamp=%lu, host_stamp=%lu, device_to_host=%lu", dev_stamp, host_stamp, device_to_host_);
  }

  if (UNLIKELY(dev_stamp < last_device_stamp_))
  {
    RCLCPP_WARN(get_logger(), "Device stamp reload, last=%lu, now=%lu", last_device_stamp_, dev_stamp);
    device_to_host_ = host_stamp - dev_stamp;
  }

  cap_stamp = dev_stamp + device_to_host_;
  cap_stamp -= int64(3*1e3 + exposure_time_*0.5) * 1000ull; // 3ms delay + exposure time(us) / 2
  last_device_stamp_ = dev_stamp;
  RCLCPP_DEBUG(get_logger(), "id: %d, dt: %lf ms", frame.stFrameInfo.nFrameNum, (cap_stamp - last_cap_stamp_) / 1e6);
  last_cap_stamp_ = cap_stamp;

  sensor_msgs::msg::Image::UniquePtr p_img_msg = std::make_unique<sensor_msgs::msg::Image>();
  if (UNLIKELY(frame.stFrameInfo.nFrameLen > p_img_msg->data.max_size()))
  {
    RCLCPP_ERROR_ONCE(get_logger(), "image bytes exceed max available size");
    return;
  }

  p_img_msg->header.frame_id = this->get_name();
  if (is_use_camera_stamp_)
  {
    p_img_msg->header.stamp.nanosec = cap_stamp % 1000'000'000ull;
    p_img_msg->header.stamp.sec = cap_stamp / 1000'000'000ull;
  }
  else
  {
    p_img_msg->header.stamp = this->now() - std::chrono::microseconds(int64(3*1e3 + exposure_time_*0.5));
  }
  
  p_img_msg->is_bigendian = false;
  p_img_msg->width = frame.stFrameInfo.nWidth;
  p_img_msg->height = frame.stFrameInfo.nHeight;

  try
  {
    p_img_msg->step = frame.stFrameInfo.nWidth * step_coef_.at(pixel_format_);
    p_img_msg->encoding = image_encodings_.at(pixel_format_);
  }
  catch(const std::exception& e)
  {
    RCLCPP_ERROR(get_logger(), "Image encoding error: %s", e.what());
    return;
  }

  p_img_msg->data.resize(p_img_msg->height * p_img_msg->step);

  // convert camera image to User need
  MV_CC_PIXEL_CONVERT_PARAM convert_param{};
  convert_param.nWidth = frame.stFrameInfo.nWidth;
  convert_param.nHeight = frame.stFrameInfo.nHeight;
  convert_param.enSrcPixelType = frame.stFrameInfo.enPixelType;
  convert_param.pSrcData = frame.pBufAddr.get();
  convert_param.nSrcDataLen = frame.stFrameInfo.nFrameLen;
  convert_param.enDstPixelType = pixel_format_;
  convert_param.pDstBuffer = p_img_msg->data.data();
  convert_param.nDstBufferSize = static_cast<unsigned int>(p_img_msg->data.size());

  MV_CC_ConvertPixelType(hCamera_, &convert_param);
  if (convert_param.nDstLen < p_img_msg->data.size())
  {
    RCLCPP_ERROR(get_logger(), "nFrameLen < data.size(), len=%d", convert_param.nDstLen);
    return;
  }

  pub_image_.publish(std::move(p_img_msg), camera_info_);
}

void HIK::image_customer()
{
  Frame frame;
  if (!frame_queue_.try_dequeue(frame))
    return;
  
  if (UNLIKELY(frame_queue_.size_approx() >= frame_queue_.max_capacity()-1))
  {
    RCLCPP_WARN(get_logger(), "Queue is full: %ld", frame_queue_.size_approx());
  }

  std::future<void> res1 = std::async(
    std::launch::async,
    [this](const Frame& frame){ this->image_callback(frame); },
    std::ref(frame));

  const auto now_cap_stamp = std::chrono::high_resolution_clock::now();
  const auto duration = std::chrono::duration_cast<std::chrono::duration<double>>(now_cap_stamp - last_record_cap_stamp_);
  if(duration.count() >= 1.0 / record_fps_)
  {
    last_record_cap_stamp_ = now_cap_stamp;
    std::future<void> res2 = std::async(
      std::launch::async,
      [this](const Frame& frame){ this->record_callback(frame); },
      std::ref(frame));
  }
}

void HIK::record_thread()
{
  using namespace std::chrono_literals;
  std::this_thread::sleep_for(1s);

  while (rclcpp::ok())
  {
    const std::string video_file_path = record_path_ + getNowDate() + ".mp4";
    cv::VideoWriter recorder;
    recorder.open(
      video_file_path,
      cv::CAP_ANY,
      cv::VideoWriter::fourcc('m', 'p', '4', 'v'),
      record_fps_,
      video_size_,
      true);
    
    if (!recorder.isOpened())
    {
      RCLCPP_ERROR_ONCE(this->get_logger(), "Failed to open video file for recording.");
      std::this_thread::sleep_for(1s);
      continue;
    }

    const double available_storage_size = getAvailableStorageInGB();
    RCLCPP_INFO_ONCE(this->get_logger(), "Available Storage: %lf GB", available_storage_size);
    if (available_storage_size < reserve_storage_)
    {
      RCLCPP_ERROR_ONCE(this->get_logger(), "Storage is not enough.");
      return;
    }

    auto start_stamp = std::chrono::high_resolution_clock::now();
    while (rclcpp::ok())
    {
      std::unique_lock<std::mutex> lock(record_mtx_);
      record_cv_.wait(lock, [this] { return is_ready_to_record_.load(); });
      is_ready_to_record_.store(false);

      recorder.write(*record_image_);

      const auto now_stamp = std::chrono::high_resolution_clock::now();      
      if ((now_stamp - start_stamp) > 15s)
      {
        start_stamp = now_stamp;
        recorder.release();
        break;
      }
    }
  }  
}

void HIK::record_callback(const Frame& frame)
{
  sensor_msgs::msg::Image::SharedPtr p_img_msg = std::make_shared<sensor_msgs::msg::Image>();
  if (UNLIKELY(frame.stFrameInfo.nFrameLen > p_img_msg->data.max_size()))
  {
    RCLCPP_ERROR_ONCE(get_logger(), "image bytes exceed max available size");
    return;
  }

  p_img_msg->header.frame_id = this->get_name();
  p_img_msg->header.stamp = this->now();
  p_img_msg->is_bigendian = false;
  p_img_msg->width = frame.stFrameInfo.nWidth;
  p_img_msg->height = frame.stFrameInfo.nHeight;

  try
  {
    p_img_msg->step = frame.stFrameInfo.nWidth * step_coef_.at(pixel_format_);
    p_img_msg->encoding = image_encodings_.at(pixel_format_);
  }
  catch(const std::exception& e)
  {
    RCLCPP_ERROR(get_logger(), "Image encoding error: %s", e.what());
    return;
  }

  p_img_msg->data.resize(p_img_msg->height * p_img_msg->step);

  // convert camera image to User need
  MV_CC_PIXEL_CONVERT_PARAM convert_param{};
  convert_param.nWidth = frame.stFrameInfo.nWidth;
  convert_param.nHeight = frame.stFrameInfo.nHeight;
  convert_param.enSrcPixelType = frame.stFrameInfo.enPixelType;
  convert_param.pSrcData = frame.pBufAddr.get();
  convert_param.nSrcDataLen = frame.stFrameInfo.nFrameLen;
  convert_param.enDstPixelType = pixel_format_;
  convert_param.pDstBuffer = p_img_msg->data.data();
  convert_param.nDstBufferSize = static_cast<unsigned int>(p_img_msg->data.size());

  MV_CC_ConvertPixelType(hCamera_, &convert_param);

  if (convert_param.nDstLen < p_img_msg->data.size())
  {
    RCLCPP_ERROR(get_logger(), "nFrameLen < data.size(), len=%d", convert_param.nDstLen);
    return;
  }

  {
    std::lock_guard<std::mutex> lock(record_mtx_);
    record_image_ = std::make_shared<cv::Mat>(cv_bridge::toCvShare(p_img_msg)->image);
    is_ready_to_record_.store(true);
    record_cv_.notify_one();
  }
}

double HIK::getAvailableStorageInGB()
{
  const std::string exe_path = std::filesystem::current_path().string();
  
  struct statfs diskInfo;
	statfs(exe_path.c_str(), &diskInfo);
  const __fsword_t block_size           = diskInfo.f_bsize;               //每个block里包含的字节数
	const __fsword_t available_disk_size  = diskInfo.f_bavail * block_size; //可用空间大小
  
  return available_disk_size >> 30;
}

void HIK::capture()
{
  /*
    经测试, GetImageBuffer 并不会占用数据的传输时间(8位深*1440*1080=1.5M, 传输约3ms)
    传入等待时间只是单纯的查看是否有可用缓存, 如果有可用缓存会立即返回
    GetImageBuffer在有图的时候只会占用非常少的时间用来查询
  */
  MV_FRAME_OUT out_frame{};

  if (MV_OK != MV_CC_GetImageBuffer(hCamera_, &out_frame, 1000))
    return;

  image_callback_ex(out_frame.pBufAddr, &out_frame.stFrameInfo, this);

  MV_CC_FreeImageBuffer(hCamera_, &out_frame);
}

std::optional<MV_CC_DEVICE_INFO> HIK::searchCameraByAscn(const MV_CC_DEVICE_INFO_LIST& device_info_list, const std::string& camera_acsn)
{
  // Search Camera by acsn
  MV_CC_DEVICE_INFO *device_info = nullptr;
  for (unsigned int i = 0; i < device_info_list.nDeviceNum; i++)
  {
    RCLCPP_DEBUG(get_logger(), "[device %d]:\n", i);
    MV_CC_DEVICE_INFO* pDeviceInfo = device_info_list.pDeviceInfo[i];

    if (nullptr == pDeviceInfo)
    {
      continue;
    }

    if (!(pDeviceInfo->nTLayerType & (MV_USB_DEVICE | MV_GIGE_DEVICE)))
    {
      RCLCPP_WARN(get_logger(), "Not support.\n");
      continue;
    }

    std::string chSerialNumber{};

    if (pDeviceInfo->nTLayerType == MV_USB_DEVICE)
    {
      const auto info = pDeviceInfo->SpecialInfo.stUsb3VInfo;
      chSerialNumber = reinterpret_cast<const char*>(info.chSerialNumber);
      RCLCPP_DEBUG(get_logger(), "UserDefinedName: %s\n", info.chUserDefinedName);
      RCLCPP_DEBUG(get_logger(), "Serial Number: %s\n", info.chSerialNumber);
      RCLCPP_DEBUG(get_logger(), "Device Number: %d\n\n", info.nDeviceNumber);
    }
    else if (pDeviceInfo->nTLayerType == MV_GIGE_DEVICE)
    {
      const auto info = pDeviceInfo->SpecialInfo.stGigEInfo;
      const unsigned int nCurrentIp = info.nCurrentIp;
      const int ip_1 = ((nCurrentIp & 0xff000000) >> 24);
      const int ip_2 = ((nCurrentIp & 0x00ff0000) >> 16);
      const int ip_3 = ((nCurrentIp & 0x0000ff00) >> 8);
      const int ip_4 = (nCurrentIp & 0x000000ff);

      chSerialNumber = reinterpret_cast<const char*>(info.chSerialNumber);
      RCLCPP_DEBUG(get_logger(), "UserDefinedName: %s\n", info.chUserDefinedName);
      RCLCPP_DEBUG(get_logger(), "Serial Number: %s\n", info.chSerialNumber);
      RCLCPP_DEBUG(get_logger(), "CurrentIp: %d.%d.%d.%d\n" , ip_1, ip_2, ip_3, ip_4);
    }    

    if (camera_acsn == chSerialNumber)
    {
      device_info = pDeviceInfo;
    }
  }

  if (nullptr == device_info)
  {
    return std::nullopt;
  }
  else
  {
    return *device_info;
  }
}

void HIK::openCamera(void **hCamera, MV_CC_DEVICE_INFO *device_info)
{
  if (MV_OK != MV_CC_CreateHandle(hCamera, device_info))
  {
    // RCLCPP_ERROR(get_logger(), "Failed to create handle.");
    throw std::runtime_error("Failed to create handle.");
  }
  if (MV_OK != MV_CC_OpenDevice(*hCamera))
  {
    // RCLCPP_ERROR(get_logger(), "Failed to open device.");
    throw std::runtime_error("Failed to open device.");
  }
}

void HIK::configCamera(void *hCamera, MV_CC_DEVICE_INFO *device_info)
{
  if (!MV_CC_IsDeviceConnected(hCamera))
  {
    throw std::runtime_error("Device is not connected.");
  }

  // Detection network optimal package size(It only works for the GigE camera)
  if (device_info->nTLayerType == MV_GIGE_DEVICE)
  {
    const int nPacketSize = MV_CC_GetOptimalPacketSize(hCamera);
    if (nPacketSize > 0)
    {
      const auto nRet = MV_CC_SetIntValue(hCamera,"GevSCPSPacketSize",nPacketSize);
      if(MV_OK != nRet)
      {
        RCLCPP_ERROR(get_logger(), "Set Packet Size fail: %s", CommonErrorCode_to_Str.at(nRet).c_str());
      }
      else
      {
        RCLCPP_INFO(get_logger(), "Set Packet Size: %d", nPacketSize);
      }
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "Get Packet Size fail: nPacketSize = %d", nPacketSize);
    }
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
  MV_CC_SetFloatValue(hCamera, "AcquisitionFrameRate", camera_fps);

  // MV_CC_SetBoolValue(hCamera, "AcquisitionFrameRateEnable", false);

  // 设置触发模式为off
  MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_OFF);
  // // 设置触发模式为on, 软触发
  // MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_ON);
  // MV_CC_SetEnumValue(hCamera, "TriggerSource", MV_TRIGGER_SOURCE_SOFTWARE);

  MV_CC_SetEnumValue(hCamera, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  MV_CC_SetEnumValue(hCamera, "ExposureMode", MV_EXPOSURE_MODE_TIMED);

  exposure_time_ = get_parameter("exposure_time").as_double();
  MV_CC_SetFloatValue(hCamera, "ExposureTime", exposure_time_);

  MV_CC_SetEnumValue(hCamera, "GainAuto", MV_GAIN_MODE_OFF);

  gain_ = get_parameter("gain").as_double();
  MV_CC_SetFloatValue(hCamera, "Gain", gain_);

  // 需要设置设备图像缓存大小, 因为软触发的异步取图会有图像堆积
  MV_CC_SetImageNodeNum(hCamera, 1);
  // "Gamma";

  MV_CC_SetBayerFilterEnable(hCamera, true);
  // Bayer的插值方法 0-快速 1-均衡 2-最优（默认为最优）
  MV_CC_SetBayerCvtQuality(hCamera, 0);

  const bool use_ReverseX = get_parameter("ReverseX").as_bool();
  const bool use_ReverseY = get_parameter("ReverseY").as_bool();
  MV_CC_SetBoolValue(hCamera, "ReverseX", use_ReverseX);
  MV_CC_SetBoolValue(hCamera, "ReverseY", use_ReverseY);

}

void HIK::configRecord(void *hCamera)
{
  if (!MV_CC_IsDeviceConnected(hCamera))
  {
    throw std::runtime_error("Device is not connected.");
  }

  MVCC_INTVALUE image_width;
  MVCC_INTVALUE image_height;
  MV_CC_GetIntValue(hCamera, "Width", &image_width);
  MV_CC_GetIntValue(hCamera, "Height", &image_height);
  video_size_ = cv::Size(image_width.nCurValue, image_height.nCurValue);

  record_fps_ = get_parameter("record_fps").as_int();
  if (record_fps_ <= 0)
  {
    RCLCPP_ERROR(get_logger(), "Invalid record_fps: %d, use default: 30", record_fps_);
    record_fps_ = 30;
  }
  record_quality_ = get_parameter("record_quality").as_int();
  if (record_quality_ <= 0)
  {
    RCLCPP_ERROR(get_logger(), "Invalid record_quality: %d, use default: 80%%", record_quality_);
    record_quality_ = 80;
  }

  reserve_storage_ = get_parameter("reserve_storage").as_double();
  if (reserve_storage_ <= 0)
  {
    RCLCPP_ERROR(get_logger(), "Invalid reserve_storage: %lf, use default: 40GB", reserve_storage_);
    reserve_storage_ = 40.0;
  }

  last_record_cap_stamp_ = std::chrono::high_resolution_clock::now();

  const auto pkg_path = ament_index_cpp::get_package_share_directory("camera_bridge");
  record_path_ = std::string("record/") + this->get_name() + "/" + getNowDate() + "/";
  if (!std::filesystem::exists(record_path_))
  {
    std::filesystem::create_directories(record_path_);
    RCLCPP_INFO(get_logger(), "Record path not find, create: %s", record_path_.c_str());
  }

  record_thread_ = std::thread(&HIK::record_thread, this);
}

rcl_interfaces::msg::SetParametersResult HIK::parametersCallback(const std::vector<rclcpp::Parameter> &parameters)
{
  auto result = rcl_interfaces::msg::SetParametersResult();
  result.successful = true;
  for (auto parameter : parameters)
  {
    rclcpp::ParameterType parameter_type = parameter.get_type();
    if (rclcpp::ParameterType::PARAMETER_NOT_SET == parameter_type)
    {
      RCLCPP_INFO(
        this->get_logger(), "parameter '%s' deleted successfully",
        parameter.get_name().c_str()
      );
      result.successful &= true;
    }
    
    const auto parameter_name = parameter.get_name();
    const auto parameter_value = parameter.as_double();
    if ("exposure_time" == parameter_name)
    {
      exposure_time_ = parameter_value;
      const int nRet = MV_CC_SetFloatValue(hCamera_, "ExposureTime", parameter_value);
      if (MV_OK != nRet)
      {
        result.successful = false;
        RCLCPP_ERROR(this->get_logger(), "Failed to set ExposureTime: %s", CommonErrorCode_to_Str.at(nRet).c_str());
      }
    }
    else if ("gain" == parameter_name)
    {
      gain_ = parameter_value;
      const int nRet = MV_CC_SetFloatValue(hCamera_, "Gain", parameter_value);
      if (MV_OK != nRet)
      {
        result.successful = false;
        RCLCPP_ERROR(this->get_logger(), "Failed to set Gain: %s", CommonErrorCode_to_Str.at(nRet).c_str());
      }
    }
    else
    {
      result.successful = false;
      result.reason = "Unsupport parameter: " + parameter_name;
    }
  }
  return result;
}

void HIK::declareParams()
{
  try
  {
    using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
    using P = rclcpp::ParameterValue;

    const ParamsMap params{
      {"exposure_time",       P(2000.0)},
      {"gain",                P(16.0)},
      {"camera_acsn",         P("null")},
      {"camera_namespace",    P("null")},
      {"fps",                 P(160.0)},
      {"use_sensor_data_qos", P(false)},
      {"use_callback",        P(false)},
      {"use_camera_stamp",    P(true)},
      {"ReverseX",            P(false)},
      {"ReverseY",            P(false)},
      {"use_record",          P(false)},
      {"record_fps",          P(30)},
      {"record_quality",      P(80)},
      {"reserve_storage",     P(40.0)}
    };

    declare_parameters("", params);
  }
  catch(const std::runtime_error& e)
  {
    RCLCPP_FATAL(get_logger(), "Declare Params error: %s", e.what());
    exit(101);
  }
}

void HIK::checkParams()
{
  try
  {
    const auto params_name = list_parameters({}, 1).names;
    if (params_name.empty())
    {
      RCLCPP_ERROR(get_logger(), "No Parameters Loaded.");
      exit(101);
    }

    const auto show_params = get_parameters(params_name);

    for (const auto& param : show_params)
    {
      RCLCPP_INFO(get_logger(), "%s = %s", param.get_name().c_str(), param.value_to_string().c_str());
    }
  }
  catch(const std::runtime_error& e)
  {
    RCLCPP_FATAL(get_logger(), "Load Params error: %s", e.what());
    exit(101);
  }
}

HIK::~HIK()
{
  if (catpure_thread_.joinable())
  {
    catpure_thread_.join();
  }

  if (image_customer_.joinable())
  {
    image_customer_.join();
  }

  if (record_thread_.joinable() || is_use_record_)
  {
    record_thread_.join();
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
