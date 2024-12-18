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

//HK api
#include "MvCameraControl.h"

#include <unordered_map>
#include <functional>
#include <sensor_msgs/image_encodings.hpp>

#include <fstream>

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

namespace CameraBridge
{
class HIK : public rclcpp::Node
{
private:
  std::unordered_map<int, std::string> CommonErrorCode_to_Str = {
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

  void *hCamera_ = nullptr;
  MV_CC_DEVICE_INFO_LIST device_list_{};
  MvGvspPixelType pixel_format_ = PixelType_Gvsp_BGR8_Packed;

  image_transport::CameraPublisher pub_image_;
  std::shared_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
  std::shared_ptr<camera_info_manager::CameraInfo> camera_info_;
  
  std::thread catpure_thread_;

  void declareParams();
  void checkParams();

  void openCamera(MV_CC_DEVICE_INFO *camera_info);
  void configCamera(void *hCamera);

  void captureLoop();

  void __stdcall image_callback_ex(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser);
  inline static void __stdcall image_callback_ex_static(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser)
  {
    static_cast<HIK*>(pUser)->image_callback_ex(pData, pFrameInfo, pUser);
  }

  // TODO: Remove Test
  std::ofstream data_ofs_;
  static constexpr bool use_output_stamp_ = false;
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