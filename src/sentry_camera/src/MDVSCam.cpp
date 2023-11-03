//// C++
//#include <memory>
//#include <string>
//#include <thread>
//#include <vector>
//
//// MindVision Camera SDK
//#include <CameraApi.h>
//
//// ROS
//#include <rclcpp/rclcpp.hpp>
//#include <rclcpp/logging.hpp>
//#include <sensor_msgs/msg/image.hpp>
//#include <sensor_msgs/msg/camera_info.hpp>
//#include <image_transport/image_transport.hpp>
//#include <camera_info_manager/camera_info_manager.hpp>
//
//const std::string nodeName = "sentry_camera";
//const int maxReadCamNum = 8;
//
//
//class CamNodeMDVS : public rclcpp::Node
//{
//public:
//    explicit CamNodeMDVS(const std::string& acSn) : Node(nodeName)
//    {
//        RCLCPP_INFO(this->get_logger(), "Openning MDVS Camera!");
//        CameraSdkInit(1);
//        tSdkCameraDevInfo tCameraEnumList[maxReadCamNum];
//        int iCameraCounts = maxReadCamNum; // 注意，piNums指向的值必须初始化，且不超过pCameraList数组元素个数，
//        iStatus = CameraEnumerateDevice(tCameraEnumList, &iCameraCounts);   // 枚举设备，并建立设备列表
//        RCLCPP_INFO(this->get_logger(), "MDVS SDK: Enumerate State = %d", iStatus);
//        RCLCPP_INFO(this->get_logger(), "MDVS SDK: Found camera count = %d", iCameraCounts);
//
//        // 没有连接设备
//        if (iCameraCounts == 0)
//        {
//            RCLCPP_ERROR(this->get_logger(), "MDVS SDK: No camera found!");
//            return;
//        }
//        int nowCamIdx = 0;
//        while(nowCamIdx<iCameraCounts &&
//            nowCamIdx<maxReadCamNum &&
//            tCameraEnumList[nowCamIdx].acSn!=acSn)
//            nowCamIdx++;
//        if(nowCamIdx>=iCameraCounts || nowCamIdx>=maxReadCamNum)
//        {
//            RCLCPP_ERROR(this->get_logger(), "MDVS SDK: No corresponding acSn found!");
//            return;
//        }
//        iStatus = CameraInit(tCameraEnumList+nowCamIdx, -1, -1, &hCamera); // 相机初始化。初始化成功后，才能调用任何其他相机相关的操作接口
//        RCLCPP_INFO(this->get_logger(), "MDVS SDK: Init state = %d", iStatus);
//        if (iStatus != CAMERA_STATUS_SUCCESS)
//        {
//            RCLCPP_ERROR(this->get_logger(), "MDVS SDK: Init failed!");
//            return;
//        }
//        // 获得相机的特性描述结构体。该结构体中包含了相机可设置的各种参数的范围信息。决定了相关函数的参数
//        tSdkCameraCapbility tCapability; // 设备描述信息
//        CameraGetCapability(hCamera, &tCapability);
//        camWidth = tCapability.sResolutionRange.iWidthMax;
//        camHeight = tCapability.sResolutionRange.iHeightMax;
//        cameraInit();
//
//        bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", false);
//        auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
//        camPub = image_transport::create_camera_publisher(this, "image_raw", qos);
//
//        // Load camera info
//        cameraName = this->declare_parameter("cameraName", acSn);
//        cameraInfoManager =
//            std::make_unique<camera_info_manager::CameraInfoManager>(this, cameraName);
//        auto cameraInfoURL = this->declare_parameter(
//            "cameraInfoURL", "package://mindvision_camera/config/camera_info.yaml");
//        if (cameraInfoManager->validateURL(cameraInfoURL))
//        {
//            cameraInfoManager->loadCameraInfo(cameraInfoURL);
//            cameraInfoMsg = cameraInfoManager->getCameraInfo();
//        }
//        else
//        {
//            RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", cameraInfoURL.c_str());
//        }
//        imageMsg.data.reserve(camWidth * camHeight * 3);
//        captureThread = std::thread(&CamNodeMDVS::captureFunc, this);
//    }
//
//    void cameraInit()
//    {
//        CameraSetTriggerMode(hCamera, 0);
//        CameraSetTriggerCount(hCamera, 1);
//        CameraSetAeState(hCamera, false);
//        CameraSetExposureTime(hCamera, 2 * 1000); // 2*1000
//        CameraSetAnalogGain(hCamera, 64);
//        CameraSetGamma(hCamera, 100);
//        CameraSetContrast(hCamera, 100);
//        int CameraGainR = 160, CameraGainG = 130, CameraGainB = 100;
//        CameraSetGain(hCamera, CameraGainR, CameraGainG, CameraGainB);
//        /*
//            让SDK进入工作模式，开始接收来自相机发送的图像
//            数据。如果当前相机是触发模式，则需要接收到
//            触发帧以后才会更新图像。
//        */
//        CameraPlay(hCamera);
//        /*
//            其他的相机参数设置
//            例如 CameraSetExposureTime   CameraGetExposureTime  设置/读取曝光时间
//            CameraSetImageResolution  CameraGetImageResolution 设置/读取分辨率
//            CameraSetGamma、CameraSetContrast、CameraSetGain等设置图像伽马、对比度、RGB数字增益等等。
//            更多的参数的设置方法，，清参考MindVision_Demo。本例程只是为了演示如何将SDK中获取的图像，转成OpenCV的图像格式,以便调用OpenCV的图像处理函数进行后续开发
//        */
//        CameraSetIspOutFormat(hCamera, CAMERA_MEDIA_TYPE_BGR8);
//    }
//
//    void captureFunc()
//    {
//        tSdkFrameHead sFrameInfo;     // 帧信息
//
//        int failCount = 0;
//        while(rclcpp::ok())
//        {
//            static int flag = 0;
//            flag = 0;
//            iStatus = CameraGetImageBufferPriority(hCamera, &sFrameInfo, &pbyBuffer, 20, CAMERA_GET_IMAGE_PRIORITY_NEWEST);
//            if (iStatus == CAMERA_STATUS_SUCCESS)
//            {
//                CameraImageProcess(hCamera, pbyBuffer, imageMsg.data.data(), &sFrameInfo);
//                if (flipImage)
//                    CameraFlipFrameBuffer(imageMsg.data.data(), &sFrameInfo, 3);
//                cameraInfoMsg.header.stamp = imageMsg.header.stamp = this->now();
//                imageMsg.height = sFrameInfo.iHeight;
//                imageMsg.width = sFrameInfo.iWidth;
//                imageMsg.step = sFrameInfo.iWidth * 3;
//                imageMsg.data.resize(sFrameInfo.iWidth * sFrameInfo.iHeight * 3);
//
//                camPub.publish(imageMsg, cameraInfoMsg);
//
//                failCount = 0;
//            }
//            else
//            {
//                RCLCPP_WARN(this->get_logger(), "MDVS SDK: Failed to get image buffer, status = %d", iStatus);
//                failCount++;
//            }
//
//            if (nullptr != pbyBuffer)
//                CameraReleaseImageBuffer(hCamera, pbyBuffer);
//
//            if (failCount > 5)
//            {
//                RCLCPP_FATAL(this->get_logger(), "MDVS SDK: Failed to get image buffer, exit!");
//                rclcpp::shutdown();
//            }
//        }
//    }
//
//    ~CamNodeMDVS() override
//    {
//        if(captureThread.joinable())
//            captureThread.join();
//
//        if (nullptr != pbyBuffer)
//            CameraReleaseImageBuffer(hCamera, pbyBuffer);
//        CameraUnInit(hCamera); // 反初始化相机
//
//        RCLCPP_INFO(this->get_logger(), "MDVS SDK: Camera node destroyed!");
//    }
//
//private:
//        int hCamera;              // 设备句柄
//        int iStatus = -1;         // 返回状态
//        int camWidth, camHeight;
//        std::string cameraName;
//        std::thread captureThread;
//        BYTE *pbyBuffer;
//
//        sensor_msgs::msg::Image imageMsg;
//        sensor_msgs::msg::CameraInfo cameraInfoMsg;
//        std::unique_ptr<camera_info_manager::CameraInfoManager> cameraInfoManager;
//        image_transport::CameraPublisher camPub;
//
//
//        int gainR, gainG, gainB; // RGB Gain
//        bool flipImage = false;
//
//};
//
//int main(int argc, char *argv[])
//{
//    rclcpp::init(argc, argv);
//    rclcpp::spin(std::make_shared<CamNodeMDVS>("shit"));
//    rclcpp::shutdown();
//    return 0;
//}
