// C++
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>
#include "MvCameraControl.h" //HK api

// ROS
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/logging.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <image_transport/image_transport.hpp>
#include <camera_info_manager/camera_info_manager.hpp>

const std::string nodeName = "sentry_camera";
const int maxReadCamNum = 8;


class CamNodeHK : public rclcpp::Node
{
public:
    explicit CamNodeHK(const rclcpp::NodeOptions & options) : Node(nodeName, options)
    {
        RCLCPP_INFO(this->get_logger(), "Openning HK Camera!");
        MV_CC_DEVICE_INFO_LIST stDeviceList;
        memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
        nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &stDeviceList);
        int iCameraCounts = stDeviceList.nDeviceNum;
        RCLCPP_INFO(this->get_logger(), "HK SDK: Enumerate State = %d", nRet);
        RCLCPP_INFO(this->get_logger(), "HK SDK: Found camera count = %d", iCameraCounts);

        // 没有连接设备
        if (iCameraCounts == 0) 
        {
            RCLCPP_ERROR(this->get_logger(), "HK SDK: No camera found!");
            return;
        }
        int nowCamIdx = 0;
        while(nowCamIdx<iCameraCounts && nowCamIdx<maxReadCamNum)
        {
            const MV_USB3_DEVICE_INFO &spInfo = stDeviceList.pDeviceInfo[nowCamIdx]->SpecialInfo.stUsb3VInfo;
            const std::string cameraAcSn = (const char *)spInfo.chSerialNumber;
            if(cameraAcSn == "DA0498789") break;
            nowCamIdx++;
        }
        if(nowCamIdx>=iCameraCounts || nowCamIdx>=maxReadCamNum)
        {
            RCLCPP_ERROR(this->get_logger(), "HK SDK: No corresponding acSn found!");
            return;
        }    
        nRet = MV_CC_CreateHandle(&hCamera, stDeviceList.pDeviceInfo[nowCamIdx]); // 相机初始化。初始化成功后，才能调用任何其他相机相关的操作接口
        MV_CC_OpenDevice(hCamera); // connect with the camera
        RCLCPP_INFO(this->get_logger(), "HK SDK: Init state = %d", nRet);
        if (nRet != MV_OK) 
        {
            RCLCPP_ERROR(this->get_logger(), "HK SDK: Init failed!");
            return;
        }
        // 获得相机的特性描述结构体。该结构体中包含了相机可设置的各种参数的范围信息。决定了相关函数的参数
        nRet = MV_CC_GetIntValue(hCamera, "Width", &stTempIntVal);
        camWidth = stTempIntVal.nCurValue;
        nRet = MV_CC_GetIntValue(hCamera, "Height", &stTempIntVal);
        camHeight = stTempIntVal.nCurValue;
        cameraInit();

        bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", false);
        auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
        camPub = image_transport::create_camera_publisher(this, "/camera/image_raw", qos);

        // Load camera info
        cameraName = this->declare_parameter("cameraName", "DA0498789");
        cameraInfoManager =
            std::make_unique<camera_info_manager::CameraInfoManager>(this, cameraName);

        auto cameraInfoURL = this->declare_parameter(
            "cameraInfoURL", "file:///home/ubuntu/Documents/code/Sentry_AutoSystem/src/sentry_camera/config/DA0710001.yaml");
        if (cameraInfoManager->validateURL(cameraInfoURL)) 
        {
            cameraInfoManager->loadCameraInfo(cameraInfoURL);
            cameraInfoMsg = cameraInfoManager->getCameraInfo();
        } 
        else 
        {
            RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", cameraInfoURL.c_str());
        }
        imageMsg.data.resize(camWidth * camHeight * 3);
        imageMsg.header.frame_id = "camera_optical_frame";
        imageMsg.encoding = "rgb8";
        captureThread = std::thread(&CamNodeHK::captureFunc, this);
    }

    void cameraInit()
    {
        MV_CC_SetEnumValue(hCamera, "PixelFormat", 0x01080009); // 0x01080009 for BayerRG8
        MV_CC_SetEnumValue(hCamera, "ADCBitDepth", 0);          // 0 for Bits_8, 3 for Bits_12

        MV_CC_SetFloatValue(hCamera, "AcquisitionFrameRate", 240);       // this seems to be unuseful, becauseof the operations above
        MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_OFF); // 设置触发模式为off

        MV_CC_SetEnumValue(hCamera, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
        MV_CC_SetEnumValue(hCamera, "ExposureMode", MV_EXPOSURE_MODE_TIMED);
        MV_CC_SetFloatValue(hCamera, "ExposureTime", 20000);

        MV_CC_SetEnumValue(hCamera, "GainAuto", MV_GAIN_MODE_OFF);
        MV_CC_SetFloatValue(hCamera, "Gain", 8);
        "Gamma";

        MV_CC_StartGrabbing(hCamera); // 开始取流
        memset(&payLoadSize, 0, sizeof(MVCC_INTVALUE));
        MV_CC_GetIntValue(hCamera, "PayloadSize", &payLoadSize);
        // MV_CC_SetGrabStrategy(hCamera, MV_GrabStrategy_LatestImagesOnly);
    }

    void captureFunc()
    {
        MV_FRAME_OUT_INFO_EX sFrameInfo;     // 帧信息
        MV_FRAME_OUT stOutFrame;
        int failCount = 0;
        static MV_CC_PIXEL_CONVERT_PARAM stConvertParam;
        int imgCount = 0;

        while(rclcpp::ok())
        {
            memset(&stConvertParam, 0, sizeof(MV_CC_PIXEL_CONVERT_PARAM));
            nRet = MV_CC_GetImageBuffer(hCamera, &stOutFrame, 20);
            
            if (nRet == MV_OK)
            {
                sFrameInfo = stOutFrame.stFrameInfo;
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
                stConvertParam.pDstBuffer = imageMsg.data.data();
                stConvertParam.nDstBufferSize = sFrameInfo.nWidth * sFrameInfo.nHeight * 3;
                nRet = MV_CC_ConvertPixelType(hCamera, &stConvertParam);
                

                cameraInfoMsg.header.stamp = imageMsg.header.stamp = this->now();
                imageMsg.height = sFrameInfo.nHeight;
                imageMsg.width = sFrameInfo.nWidth;
                imageMsg.step = sFrameInfo.nWidth * 3;
                // imageMsg.data.resize(sFrameInfo.nWidth * sFrameInfo.nHeight * 3);

                camPub.publish(imageMsg, cameraInfoMsg);
                cv::Mat mdlb(cv::Size(sFrameInfo.nWidth, sFrameInfo.nHeight), CV_8UC3, imageMsg.data.data());
                cv::imshow("shit",mdlb);
                cv::waitKey(1);
                imgCount ++ ;
                if(imgCount%240==0)
                {
                    RCLCPP_INFO(this->get_logger(), "HK SDK: Publish %d imgs", imgCount);
                }

                failCount = 0;
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "HK SDK: Failed to get image buffer, status = %d", nRet);
                failCount++;
            }

            if (NULL != stOutFrame.pBufAddr)
                MV_CC_FreeImageBuffer(hCamera, &stOutFrame);

            if (failCount > 5) 
            {
                RCLCPP_FATAL(this->get_logger(), "HK SDK: Failed to get image buffer, exit!");
                rclcpp::shutdown();
            }
        }
    }

    ~CamNodeHK() override
    {
        if(captureThread.joinable())
            captureThread.join();

        if (hCamera != nullptr)
        {
            MV_CC_StopGrabbing(hCamera);
            MV_CC_CloseDevice(hCamera);
            MV_CC_DestroyHandle(hCamera);
        }
        RCLCPP_INFO(this->get_logger(), "HK SDK: Camera node destroyed!");
    }

private:
        void *hCamera;            // 设备句柄
        int nRet = MV_OK;         // 返回状态
        int camWidth, camHeight;
        MVCC_INTVALUE stTempIntVal;
        MVCC_INTVALUE payLoadSize;
        std::string cameraName;
        std::thread captureThread;

        sensor_msgs::msg::Image imageMsg;
        sensor_msgs::msg::CameraInfo cameraInfoMsg;       
        std::unique_ptr<camera_info_manager::CameraInfoManager> cameraInfoManager;
        image_transport::CameraPublisher camPub;

        
        bool flipImage = false;

};

//int main(int argc, char *argv[])
//{
//    rclcpp::init(argc, argv);
//    rclcpp::spin(std::make_shared<CamNodeHK>("DA0710001"));
//    rclcpp::shutdown();
//    return 0;
//}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(CamNodeHK)
