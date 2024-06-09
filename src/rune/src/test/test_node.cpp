/**
 * @file test_node.cpp
 * @author Bin Li (lybin1336258176@outlook.com)
 * @brief 读取给定的视频，发送到识别节点进行一系列的测试
 * @date 2023-10-07
 * @version 0.1
 * 
 * @copyright Copyright (c) 2023 by Bin Li
 * 
 */

#include "test/test_node.hpp"

namespace rm
{
struct TestNode::Impl_
{
  const std::string kPkgName         = "rune";
  const std::string kTestVideo       = "big-9.mp4";
  const std::string kPubImgTopicName = "/camera/back/capture";
  const int kTransSpeed              = 1000 / 60;
  const std::string kPkgShareDirPath = ament_index_cpp::get_package_share_directory(kPkgName);
  const std::string kTestVideoPath   = kPkgShareDirPath + "/video/" + kTestVideo;

  cv::VideoCapture video_cap_;
  image_transport::Publisher img_puber_;
};

TestNode::TestNode() : Node("TestNode"), impl_(std::make_unique<Impl_>())
{
  RCLCPP_INFO(this->get_logger(), "Starting TestNode ...");

  impl_->img_puber_ = image_transport::create_publisher(this, impl_->kPubImgTopicName);
  Publish();
}

TestNode::~TestNode()
{
  RCLCPP_INFO(this->get_logger(), "Ending TestNode ...");
  impl_->video_cap_.release();
}

void TestNode::Publish(void)
{
  impl_->video_cap_.open(impl_->kTestVideoPath);
  if (!impl_->video_cap_.isOpened()) {
    RCLCPP_FATAL(
      this->get_logger(), "Failed to open test-video: %s", impl_->kTestVideoPath.c_str());
    rclcpp::shutdown();
  }

  cv::Mat frame;
  while (1) {
    if (!impl_->video_cap_.read(frame)) {
      RCLCPP_INFO(this->get_logger(), "Video transmission completed ...");
      return;
    }

    impl_->img_puber_.publish(
      cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg());
    cv::waitKey(impl_->kTransSpeed);
  }
}
}  // namespace rm

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin_some(std::make_shared<rm::TestNode>());
  rclcpp::shutdown();
  return 0;
}
