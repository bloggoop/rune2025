// C++
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <atomic>
#include <iostream>
// OpenCV
#include <opencv2/opencv.hpp>

// ROS
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/logging.hpp>
#include <std_msgs/msg/float64.hpp>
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

const std::string info_url = "camera_info_file";
// about topic
const std::string topic = "/capture";
}

namespace rmCamera
{

class hikCam : public rclcpp::Node
{
public:
    using setRes = rcl_interfaces::msg::SetParametersResult;
    explicit hikCam(const rclcpp::NodeOptions& options);
    ~hikCam();
    
private:
    sensor_msgs::msg::Image image_msg_;
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    image_transport::CameraPublisher camera_pub_;
    std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
    rclcpp::CallbackGroup::SharedPtr timer_group_;
    rclcpp::TimerBase::SharedPtr SoftwareTrigger;
    rclcpp::Time time_stamp_new,time_stamp;
    rmw_qos_profile_t qos;
    std::deque<rclcpp::Time> time_que_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr hz_;

    rclcpp::Time temp_time;
    // param 
    int height_;
    int width_;
    int fail_count_ = 0;
    double time_offset = 0;
    bool debug_;
    std::string camera_type_;
    std::string camera_acsn_;
    std::string camera_namespace_;
    std::string info_url_;
    // camera
    uint64 nRet = MV_OK;  // 返回状态
    void* hCamera = nullptr; // 设备句柄
    double expo_us;
    double gain_db;
    double fps;
    
    std::atomic<bool> frame_ok = true;
    MVCC_INTVALUE temp_int_;
    MV_CC_DEVICE_INFO_LIST deviceList;
    MV_CC_PIXEL_CONVERT_PARAM convertParam;

    setRes parametersCallback(const std::vector<rclcpp::Parameter>& parameters);
    void sdkList();
    void declareParams();
    void readCamInfo();
    void onTrigger();
    static void onGetFrame(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser);
    void grab(unsigned char* frameBuf,MV_FRAME_OUT_INFO_EX* pFrameInfo);
    void open(std::string& acsn);
    setRes setExpo(const double expo_us);
    setRes setGain(const double gain_db);
    //debug
    setRes setOffset(const double offset);
};

}