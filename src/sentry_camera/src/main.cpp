//#include <rclcpp/rclcpp.hpp>
//#include <sensor_msgs/msg/image.hpp>
//
//class CameraNode : public rclcpp::Node
//{
//    public:
//        CameraNode() : Node("camera_node"), count_(0)
//        {
//            publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera_image", 10);
//            timer_ = this->create_wall_timer(std::chrono::seconds(1), std::bind(&CameraNode::publishImage, this));
//        }
//
//    private:
//        void publishImage()
//        {
//            // Simulate capturing an image from a camera
//            const int width = 640;
//            const int height = 480;
//            const int channels = 3;
//            std::vector<uint8_t> image_data(width * height * channels, 0);
//            // Fill image_data with your actual image data
//
//            // Create the ROS Image message
//            sensor_msgs::msg::Image ros_image;
//            ros_image.header.stamp = this->get_clock()->now();
//            ros_image.header.frame_id = "camera_frame";
//            ros_image.width = width;
//            ros_image.height = height;
//            ros_image.step = width * channels;
//            ros_image.data = image_data;
//
//            // Publish the image
//            publisher_->publish(ros_image);
//            RCLCPP_INFO(this->get_logger(), "Published an image");
//        }
//
//        rclcpp::TimerBase::SharedPtr timer_;
//        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
//        size_t count_;
//};
//
////int main(int argc, char *argv[])
////{
////    rclcpp::init(argc, argv);
////    rclcpp::spin(std::make_shared<CameraNode>());
////    rclcpp::shutdown();
////    return 0;
////}
