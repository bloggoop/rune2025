#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <fstream>

// OpenCV
#include <opencv2/opencv.hpp>

// ROS
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

//MDVS api
#include "CameraApi.h"

namespace Pname
{
    // Parameters' Name
    const std::string exposure = "exposure_time";
    const std::string gain     = "gain";
    const std::string acsn     = "camera_acsn";
    const std::string prefix   = "camera_namespace";
    const std::string strategy = "use_sensor_data_qos";
    const std::string fps      = "fps";

    const bool output = true;

    const bool outputTime = false;

    // about topic
    const std::string topic = "/capture";
}  // namespace Pname

namespace rmCamera
{
    class mdvsCam : public rclcpp::Node
    {
        public:
        using SetRes         = rcl_interfaces::msg::SetParametersResult;
        using CamInfoManager = camera_info_manager::CameraInfoManager;
        using TimeP          = rclcpp::Time;
        explicit mdvsCam(const rclcpp::NodeOptions & options);
        ~mdvsCam()=default;
        void captureFunc();
        SetRes setExpo(const double expo_us);
        SetRes setGain(const double gain_db);
        SetRes parametersCallback(const std::vector<rclcpp::Parameter> & parameters);
        void declareParams();

        private:
        int height_;
        int width_;
        double fps_;
        int fail_count_        = 0;
        bool inited_           = false;
        std::atomic<bool> end_ = false;
        std::string info_url_;
        std::string pkg_path_;
        std::string camera_acsn_;
        std::string camera_namespace_;
        sensor_msgs::msg::Image img_;
        sensor_msgs::msg::CameraInfo camera_info_msg_;
        image_transport::CameraPublisher camera_pub_;
        std::shared_ptr<CamInfoManager> camera_info_manager_;
        OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
        std::thread catpure_thread_;
        rmw_qos_profile_t qos;
        
        //Camera
        double expo_us;
        double gain_db;
        int iCameraCounts = 1;
        int hCamera=0;
        tSdkCameraDevInfo tCameraEnumList;
        tSdkCameraCapbility tCapability;
        tSdkFrameHead sFrameInfo;
        BYTE *pbyBuffer;
        int iStatus = -1;
        
    };
    mdvsCam::mdvsCam(const rclcpp::NodeOptions & options) : Node("mdvs_camera", options)
    {
        RCLCPP_INFO(this->get_logger(), "Openning MDVS Camera.");
        pkg_path_ = ament_index_cpp::get_package_share_directory("ros_camera");
        declareParams();
        //=================== read Camera Info ======================
        {
            if (camera_info_manager_.get() == nullptr)
            {
            camera_info_manager_ = std::make_shared<CamInfoManager>(this, camera_acsn_.c_str());
            }
            if (camera_info_manager_->validateURL(info_url_))
            {
            camera_info_manager_->loadCameraInfo(info_url_);
            camera_info_msg_ = camera_info_manager_->getCameraInfo();
            } 
            else
            {
            RCLCPP_ERROR(this->get_logger(), "Invalid camera info URL: %s", info_url_.c_str());
            return;
            }
        }
        {
        //Camera init:
        if(CameraSdkInit(1)!=CAMERA_STATUS_SUCCESS)
            RCLCPP_ERROR(this->get_logger(), "CameraSdk init fail!");
        iStatus=CameraEnumerateDevice(&tCameraEnumList,&iCameraCounts);
        RCLCPP_INFO(this->get_logger(), "iStatus:%d  iCameraCounts:%d",iStatus,iCameraCounts);
        if((iStatus!=CAMERA_STATUS_SUCCESS&&iCameraCounts<=0))
            RCLCPP_ERROR(this->get_logger(), "Camera detected fail!");
        iStatus=CameraInit(&tCameraEnumList,-1,-1,&hCamera);
        if(iStatus!=CAMERA_STATUS_SUCCESS)
            RCLCPP_ERROR(this->get_logger(), "Camera init fail!");
        RCLCPP_INFO(this->get_logger(), "iStatus:%d",iStatus);
        CameraGetCapability(hCamera,&tCapability);
        width_=tCapability.sResolutionRange.iWidthMax;
        height_=tCapability.sResolutionRange.iHeightMax;
        std::string temp_acsn=tCameraEnumList.acSn;
        RCLCPP_INFO(this->get_logger(), "Find Cam:%s",temp_acsn.c_str());
        
        CameraSetTriggerMode(hCamera, 0);
        CameraSetTriggerCount(hCamera, 1);
        CameraSetAeState(hCamera, false);
        CameraSetExposureTime(hCamera, expo_us); // 曝光
        CameraSetAnalogGain(hCamera, gain_db);
        CameraSetGamma(hCamera, 100);
        CameraSetContrast(hCamera, 100);
        CameraSetFrameSpeed(hCamera,2);//0低1中2高
        int CameraGainR = 149, CameraGainG = 128, CameraGainB = 100;
        CameraSetGain(hCamera, CameraGainR, CameraGainG, CameraGainB);//增益

        CameraPlay(hCamera);
        CameraSetIspOutFormat(hCamera, CAMERA_MEDIA_TYPE_BGR8);
        //end
        }
        inited_=true;
        camera_pub_=image_transport::create_camera_publisher(this, camera_namespace_ + Pname::topic, qos);
        img_.data.resize(height_ * width_ * 3);
        img_.header.frame_id      = "camera";
        img_.header.stamp.nanosec = 0;
        img_.encoding             = "bgr8";

        params_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&mdvsCam::parametersCallback, this, std::placeholders::_1));

        catpure_thread_ = std::thread(&mdvsCam::captureFunc, this);
    }
    void mdvsCam::captureFunc()
    {
        static time_t pret = time(NULL);
        static int tmpCnt  = 0;
        static int imgCnt  = 0;
        // int last_cap_time = 0;
        // int first_grab_time = 0;
        // bool first_grab_flag = 0;
        while (rclcpp::ok())
        {
            int flag=0;
            iStatus=CameraGetImageBufferPriority(hCamera, &sFrameInfo, &pbyBuffer, 50, CAMERA_GET_IMAGE_PRIORITY_NEWEST);
            const auto nowBufTime = this->now();
            const auto calcCapTime = nowBufTime - std::chrono::microseconds(int64(3*1e3+expo_us*0.5));
            if(iStatus==CAMERA_STATUS_SUCCESS)
                CameraImageProcess(hCamera, pbyBuffer, img_.data.data(), &sFrameInfo);
            else
                flag=iStatus;
            if(pbyBuffer!=nullptr)
            {
                if(CameraReleaseImageBuffer(hCamera, pbyBuffer)!=CAMERA_STATUS_SUCCESS)
                    RCLCPP_ERROR(this->get_logger(),"CameraReleaseImageBuffer error");
            }
            if(flag!=0)
                RCLCPP_ERROR(this->get_logger(),"CameraGetImageBufferPriority error");
            {
                // if(first_grab_flag==0)
                // {
                //     first_grab_time=sFrameInfo.uiTimeStamp*100000;
                //     first_grab_flag=1;
                // }
                // //this cap time
                // int captureTimeStampNs=sFrameInfo.uiTimeStamp*100000;
                // captureTimeStampNs=captureTimeStampNs-first_grab_time;

                // auto duration_sec = captureTimeStampNs/1000000000;
                // auto duration_nsec = (captureTimeStampNs%1000000000);
                // builtin_interfaces::msg::Time this_cap_time;
                // this_cap_time.sec=duration_sec;
                // this_cap_time.nanosec=duration_nsec;
                // img_.header.stamp.sec = duration_sec;
                // img_.header.stamp.nanosec = duration_nsec;
                
                // rclcpp::Duration this_cap_time(duration_sec,static_cast<int32_t>(duration_nsec));
                // rclcpp::Time img_stamp=this_cap_time+now_time_0;//测试时间戳，保留为今后测试

                img_.header.stamp = calcCapTime;
            }
            camera_info_msg_.height = img_.height = height_;
            camera_info_msg_.width = img_.width = width_;
            img_.step=img_.width * 3;
            camera_pub_.publish(img_, camera_info_msg_);

            {
                imgCnt++;
                tmpCnt++;
                time_t nowt = time(NULL);
                if (nowt - pret >= 2)
                {
                    if (Pname::output)
                    {
                    RCLCPP_INFO(this->get_logger(),
                                "Collected %d, Current FPS %.1f",
                                imgCnt,
                                tmpCnt / double(nowt - pret));
                    pret   = nowt;
                    tmpCnt = 0;
                    }
                }
            }
        }
    }
    mdvsCam::SetRes mdvsCam::parametersCallback(const std::vector<rclcpp::Parameter> & parameters)
    {
        std::string paramName;
        for (const auto & param : parameters)
        {
            paramName = param.get_name();
            if (paramName == Pname::exposure) return setExpo(param.as_double());
            if (paramName == Pname::gain) return setGain(param.as_double());
        }
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        result.reason     = "Unknown parameter: " + paramName;
        return result;
    }
    mdvsCam::SetRes mdvsCam::setExpo(const double expo_us)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        if(CameraSetExposureTime(hCamera, expo_us)!=CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(this->get_logger(),"set CamExpo Error");
        }
        result.successful = true;
        this->expo_us     = expo_us;
        return result;
    }
    mdvsCam::SetRes mdvsCam::setGain(const double gain_db)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        if(CameraSetAnalogGain(hCamera,gain_db)==CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(this->get_logger(),"set CamGain Error");
        }
        result.successful = true;
        this->gain_db   = gain_db;
        return result;
    }
    void mdvsCam::declareParams()
    {
        // Exposure time
        expo_us = this->declare_parameter<double>(Pname::exposure, 2000.0);
        RCLCPP_INFO(this->get_logger(), "Target Exposure time: %f", expo_us);

        // Gain
        gain_db = this->declare_parameter<double>(Pname::gain, 64.0);
        RCLCPP_INFO(this->get_logger(), "Target Gain: %f", gain_db);

        // CameraAcSn
        camera_acsn_ = this->declare_parameter(Pname::acsn, "null");
        RCLCPP_INFO(this->get_logger(), "Target Camera AcSn: (%s)", camera_acsn_.c_str());

        // CameraPrefix
        camera_namespace_ = this->declare_parameter(Pname::prefix, "null");
        RCLCPP_INFO(this->get_logger(), "Camera Prefix: %s", camera_namespace_.c_str());

        // CameraType
        std::string type = this->declare_parameter("Camera Type", "MDVS");
        RCLCPP_INFO(this->get_logger(), "Camera Type: %s", type.c_str());

        // FPS
        fps_ = this->declare_parameter<double>(Pname::fps, 160.0);
        RCLCPP_INFO(this->get_logger(), "FPS: %f", fps_);

        // transport strategy
        bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", false);
        qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;

        info_url_ = "file://" + pkg_path_ + "/camera_matrix/mdvs/" + camera_acsn_ + ".yaml";
    }
    // mdvsCam::~mdvsCam()
    // {
    //     if (catpure_thread_.joinable())
    //     {
    //         catpure_thread_.join();
    //     }
    //     CameraUnInit(hCamera);
    // }//可选项析构
}

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rmCamera::mdvsCam)