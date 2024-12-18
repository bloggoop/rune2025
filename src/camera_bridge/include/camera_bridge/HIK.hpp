#pragma once
#ifndef CAMERA_BRIDGE__HIK_HPP_
#define CAMERA_BRIDGE__HIK_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/float64.hpp>

//HK api
#include "MvCameraControl.h"

#include <unordered_map>
#include <functional>

namespace CameraBridge
{
class HIK : public rclcpp::Node
{
struct Camera_Params
{

};
private:
  MV_CC_DEVICE_INFO_LIST device_list_{};
  void *hCamera_ = nullptr;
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

  std::thread catpure_thread_;

  // TODO: remove test
  rclcpp::Time cap_stamp_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_dt_;

  // std::unordered_map<int, std::function<int(MV_CC_DEVICE_INFO)>> device_handle_ = {
  //   {MV_USB_DEVICE, MV_CC_CreateHandle}
  // };

  void declareParams();
  void checkParams();

  void openCamera(MV_CC_DEVICE_INFO *camera_info);
  void configCamera(void *hCamera);

  void captureLoop();
public:
  explicit HIK(const rclcpp::NodeOptions& options);
  ~HIK();
};
  
} // namespace CameraBridge
#endif  // CAMERA_BRIDGE__HIK_HPP_