/**
 * @file test_node.cpp
 * @author Bin Li
 * @brief 读取给定的视频，发送到识别节点进行一系列的测试
 * @date 2023-10-07
 * @version 0.2
 * @copyright Copyright (c) 2023 by Bin Li
 */

 #include "test/test_node.hpp"

 namespace rune
 {
 struct TestNode::Impl_
 {
   const std::string kTestVideo       = "rune.mp4";
   const std::string kPubImgTopicName = "/camera/front/capture/rune";
   const int kTransSpeed              = 1000 / 20; // 50ms，即20帧/秒
 
 #if USE_ABS_PATH
   const std::string kTestVideoPath = "/home/cym/rune_video/" + kTestVideo;
 #else
   const std::string kPkgName         = "rune";
   const std::string kPkgShareDirPath = ament_index_cpp::get_package_share_directory(kPkgName);
   const std::string kTestVideoPath   = kPkgShareDirPath + "/video/" + kTestVideo;
 #endif
 
   cv::VideoCapture video_cap_;
   rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_puber_;
   rclcpp::TimerBase::SharedPtr timer_;
 };
 
 TestNode::TestNode(const rclcpp::NodeOptions & options) : Node("TestNode", options), impl_(std::make_unique<Impl_>())
 {
   RCLCPP_INFO(this->get_logger(), "Starting TestNode ...");
 
   // 创建 ROS2 图像发布者
   impl_->img_puber_ = this->create_publisher<sensor_msgs::msg::Image>(impl_->kPubImgTopicName, 10);
 
   // 打开视频文件
   impl_->video_cap_.open(impl_->kTestVideoPath);
   if (!impl_->video_cap_.isOpened()) {
     RCLCPP_FATAL(this->get_logger(), "Failed to open test-video: %s", impl_->kTestVideoPath.c_str());
     rclcpp::shutdown();
     return;
   }
 
   // 创建定时器，每隔 kTransSpeed 毫秒发布一帧图像
   impl_->timer_ = this->create_wall_timer(
     std::chrono::milliseconds(impl_->kTransSpeed),
     std::bind(&TestNode::PublishFrame, this));
 
   RCLCPP_INFO(this->get_logger(), "TestNode initialized successfully.");
 }
 
 TestNode::~TestNode()
 {
   RCLCPP_INFO(this->get_logger(), "Ending TestNode ...");
   impl_->video_cap_.release();
 }
 
 // 逐帧发布视频图像
 void TestNode::PublishFrame()
 {
   cv::Mat frame;
   if (!impl_->video_cap_.read(frame)) {
     RCLCPP_WARN(this->get_logger(), "Video playback finished, restarting...");
     impl_->video_cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
     return;
   }
 
   // 转换为 ROS2 图像消息并发布
   auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
   impl_->img_puber_->publish(*msg);
 
   RCLCPP_DEBUG(this->get_logger(), "Published a video frame.");
 }
 }  // namespace rune
 
 #include "rclcpp_components/register_node_macro.hpp"
 RCLCPP_COMPONENTS_REGISTER_NODE(rune::TestNode)
 