#pragma once
#ifndef CAMERA_BRIDGE__HIK_HPP_
#define CAMERA_BRIDGE__HIK_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <image_transport/image_transport.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <std_msgs/msg/float64.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sys/statfs.h>

//HK api
#include "MvCameraControl.h"

//OpenCV
#include "opencv2/opencv.hpp"

//readerwriterqueue
#include "camera_bridge/readerwriterqueue.h"
#include "camera_bridge/readerwritercircularbuffer.h"

#include <unordered_map>
#include <functional>
#include <sensor_msgs/image_encodings.hpp>
#include <string_view>
#include <future>
#include <chrono>
#include <filesystem>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <optional>

#include <fstream>

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

namespace CameraBridge
{
class HIK : public rclcpp::Node
{
private:
  const std::unordered_map<int, std::string> CommonErrorCode_to_Str = {
    {MV_OK, "Successed, no error"},
    {MV_E_HANDLE, "Error or invalid handle"},
    {MV_E_SUPPORT, "Not supported function"},
    {MV_E_BUFOVER, "Buffer overflow"},
    {MV_E_CALLORDER, "Function calling order error"},
    {MV_E_PARAMETER, "Incorrect parameter"},
    {MV_E_RESOURCE, "Applying resource failed"},
    {MV_E_NODATA, "No data"},
    {MV_E_PRECONDITION, "Precondition error, or running environment changed"},
    {MV_E_VERSION, "Version mismatches"},
    {MV_E_NOENOUGH_BUF, "Insufficient memory"},
    {MV_E_ABNORMAL_IMAGE, "Abnormal image, maybe incomplete image because of lost packet"},
    {MV_E_LOAD_LIBRARY, "Load library failed"},
    {MV_E_NOOUTBUF, "No Avaliable Buffer"},
    {MV_E_ENCRYPT, "Encryption error"},
    {MV_E_OPENFILE, "Open file error"},
    {MV_E_UNKNOW, "Unknown error"}
  };
  const std::unordered_map<int, std::string> ExceptionErrorCode_to_Str = {
    {MV_EXCEPTION_DEV_DISCONNECT, ""},
    {MV_EXCEPTION_VERSION_CHECK, ""},
  };
  std::unordered_map<MvGvspPixelType, int> step_coef_ = {
    {PixelType_Gvsp_BayerRG8, 1},
    {PixelType_Gvsp_BayerBG8, 1},
    {PixelType_Gvsp_BayerGR8, 1},
    {PixelType_Gvsp_BayerGB8, 1},
    {PixelType_Gvsp_Mono8, 1},
    {PixelType_Gvsp_RGB8_Packed, 3},
    {PixelType_Gvsp_BGR8_Packed, 3}
  };
  std::unordered_map<MvGvspPixelType, const std::string> image_encodings_ = {
    {PixelType_Gvsp_BayerRG8, sensor_msgs::image_encodings::BAYER_RGGB8},
    {PixelType_Gvsp_BayerBG8, sensor_msgs::image_encodings::BAYER_BGGR8},
    {PixelType_Gvsp_BayerGR8, sensor_msgs::image_encodings::BAYER_GRBG8},
    {PixelType_Gvsp_BayerGB8, sensor_msgs::image_encodings::BAYER_GBRG8},
    {PixelType_Gvsp_Mono8, sensor_msgs::image_encodings::MONO8},
    {PixelType_Gvsp_RGB8_Packed, sensor_msgs::image_encodings::RGB8},
    {PixelType_Gvsp_BGR8_Packed, sensor_msgs::image_encodings::BGR8}
  };

  struct Frame
  {
    std::unique_ptr<unsigned char[]> pBufAddr;
    MV_FRAME_OUT_INFO_EX stFrameInfo;
  };

  void *hCamera_ = nullptr;
  MV_CC_DEVICE_INFO device_info_{};
  MV_CC_DEVICE_INFO_LIST device_list_{};
  MvGvspPixelType pixel_format_ = PixelType_Gvsp_BGR8_Packed;

  image_transport::CameraPublisher pub_image_;
  std::shared_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
  std::shared_ptr<camera_info_manager::CameraInfo> camera_info_;
  OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;

  std::thread catpure_thread_;

  moodycamel::BlockingReaderWriterCircularBuffer<Frame> frame_queue_{15};
  std::thread image_customer_;

  bool is_use_record_ = false;
  int record_fps_ = 30;
  int record_quality_ = 80;
  double reserve_storage_ = 40.0;
  std::string record_path_;
  std::chrono::high_resolution_clock::time_point last_record_cap_stamp_;
  std::shared_ptr<cv::VideoWriter> record_writer_;
  std::mutex record_mtx_;
  cv::Size video_size_;
  std::condition_variable record_cv_;
  std::atomic<bool> is_ready_to_record_ = false;
  std::shared_ptr<cv::Mat> record_image_;
  std::thread record_thread_;

  double exposure_time_ = 2000.0;
  double gain_ = 16.0;
  bool is_use_camera_stamp_ = false;

  void record_thread();
  void record_callback(const Frame& frame);
  inline const std::string getNowDate()
  {
    // 获取当前时间点
    auto now = std::chrono::system_clock::now();

    // 转换为 time_t 类型，以便使用 std::localtime 进行格式化
    std::time_t now_time_t = std::chrono::system_clock::to_time_t(now);

    // 使用 std::localtime 将 time_t 转换为 tm 结构体
    std::tm now_tm = *std::localtime(&now_time_t);

    // 使用 stringstream 格式化日期
    std::ostringstream oss;
    oss << std::put_time(&now_tm, "%Y-%m-%d_%H-%M-%S"); // 格式为 YYYY-MM-DD_HH-MM

    return oss.str();
  }
  double getAvailableStorageInGB();


  void declareParams();
  void checkParams();

  std::optional<MV_CC_DEVICE_INFO> searchCameraByAscn(const MV_CC_DEVICE_INFO_LIST& device_info_list, const std::string& camera_acsn);
  void openCamera(void **hCamera, MV_CC_DEVICE_INFO *device_info);
  void configCamera(void *hCamera, MV_CC_DEVICE_INFO *device_info);
  void configRecord(void *hCamera);

  rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter> &parameters);

  void capture();

  void __stdcall image_callback_ex(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser);
  inline static void __stdcall image_callback_ex_static(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser)
  {
    static_cast<HIK*>(pUser)->image_callback_ex(pData, pFrameInfo, pUser);
  }
  void __stdcall exception_callback(unsigned int nMsgType, void *pUser);
  inline static void __stdcall exception_callback_static(unsigned int nMsgType, void *pUser)
  {
    static_cast<HIK*>(pUser)->exception_callback(nMsgType, pUser);
  }

  void image_callback(const Frame& frame);

  void image_customer();

  bool is_first_grab_ = true;
  uint64_t device_to_host_ = 0;
  uint64_t last_device_stamp_ = 0;
  uint64_t last_cap_stamp_ = 0;


public:
  explicit HIK(const rclcpp::NodeOptions& options);
  ~HIK();
};
  
} // namespace CameraBridge
#endif  // CAMERA_BRIDGE__HIK_HPP_