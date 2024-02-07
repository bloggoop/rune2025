// C++
// clang-format off
#include <ranges>
#include <memory>
#include <charconv>
#include <string>
#include <vector>
#include <chrono>
#include <string_view>
#include <unordered_map>
#include <random>
#include <cmath>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <image_transport/publisher.hpp>
#include "tf2_ros/static_transform_broadcaster.h"
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>

#include "autoaim_sys_interfaces/msg/armor.hpp"
#include "autoaim_sys_interfaces/msg/armors.hpp"
#include "autoaim_sys_interfaces/msg/debug_expense.hpp"
#include "drivers_interfaces/msg/serial_data.hpp"

class TestNode : public rclcpp::Node
{
private:
  std::string pub_armors_topic_name_                 = "/autoaim/armors";
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Armors>::SharedPtr       pub_armors_;
  rclcpp::TimerBase::SharedPtr timer1_;
  rclcpp::TimerBase::SharedPtr timer2_;
  rclcpp::TimerBase::SharedPtr timer3_;
  rclcpp::Publisher<drivers_interfaces::msg::SerialData>::SharedPtr pub_serial_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf2_static_broadcaster_;

  struct SendPacket
  {
    uint8_t TgtStatus{};
    uint16_t PH1{};
    float Yaw{};
    float Pitch{};
    uint32_t posPredictTrackingCount{};
    uint16_t PH2{};
    uint8_t PH3{};
  } __attribute__((packed));

public:
  explicit TestNode(const rclcpp::NodeOptions & options)
  : Node("test_node", options)
  {
    RCLCPP_INFO(this->get_logger(), "Test node start...");
    // Publish armors messages.
    pub_armors_ =
      this->create_publisher<autoaim_sys_interfaces::msg::Armors>(
        pub_armors_topic_name_, 10);
    pub_serial_ =
      this->create_publisher<drivers_interfaces::msg::SerialData>(
        "/driver/serial/send", rclcpp::SensorDataQoS());

    using std::chrono::operator""ms;
//    timer1_ =
//      this->create_wall_timer(
//        100ms,
//        std::bind(&TestNode::test_armor_publish, this));
//    timer2_ =
//      this->create_wall_timer(
//        1ms,
//        std::bind(&TestNode::test_tf2_publish, this));
    timer3_ =
      this->create_wall_timer(
        1ms,
        std::bind(&TestNode::test_serial_send, this));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    tf2_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = rclcpp::Time(0);
    t.header.frame_id = "camera_frame";
    t.child_frame_id = "gimbal_frame";
//    t.transform.translation.x = 15.45;
//    t.transform.translation.y = 0;
//    t.transform.translation.z = 30;
    t.transform.translation.x = 0;
    t.transform.translation.y = 0;
    t.transform.translation.z = 0;
    t.transform.rotation.x = 0;
    t.transform.rotation.y = 0;
    t.transform.rotation.z = 0;
    t.transform.rotation.w = 1;
    tf2_static_broadcaster_->sendTransform(t);
  }

  void test_armor_publish()
  {
    autoaim_sys_interfaces::msg::Armors armors;
    armors.header.stamp = this->now();
    armors.header.frame_id = "camera_frame";
    autoaim_sys_interfaces::msg::Armor armor;
//    armor.target_state;
    armor.label = "Three";
    armor.size = "Small";
    std::default_random_engine generator;
    generator.seed(std::chrono::system_clock::now().time_since_epoch().count());
    std::normal_distribution<double> noise(-1, 1);
    armor.pose.position.x = 5000 + 2000 * sin(this->now().seconds() / 10)  + 200 * noise(generator);
    armor.pose.position.y = 1000 + 500 * sin(this->now().seconds() / 10)  + 200 * noise(generator);
    armor.pose.position.z = 1000 + 500 * sin(this->now().seconds() / 10)  + 200 * noise(generator);
    armor.pose.orientation.x = 0;
    armor.pose.orientation.y = 0;
    armor.pose.orientation.z = 0;
    armor.pose.orientation.w = 1;
    armors.armors.emplace_back(armor);

    pub_armors_->publish(armors);
  }

  void test_tf2_publish()
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->now();
    t.header.frame_id = "gimbal_frame";
    t.child_frame_id = "odom_frame";
    // RCLCPP_INFO(this->get_logger(), "Quaternion: %lf, %lf, %lf, %lf", packet.x_q,
    // packet.y_q , packet.z_q, packet.w_q);
    tf2::Quaternion q(0, 0, 0, 1);
    // tf2::Quaternion q(0, 0, 0, 1);
    q.normalize();
    t.transform.rotation = tf2::toMsg(q);

    tf_broadcaster_->sendTransform(t);
  }

  void test_serial_send()
  {
    drivers_interfaces::msg::SerialData serial_data;
    serial_data.cmd = 1;
    SendPacket sendPacket;
//    sendPacket.Yaw = 40.0 * M_PI / 180 * sin(this->now().nanoseconds() / 500000000.0);
    sendPacket.Yaw = 40.0f * M_PI / 180.0;
//    sendPacket.Pitch = 15.0 * M_PI / 180.0 * sin(this->now().nanoseconds() / 500000000.0);
    sendPacket.Pitch = 0.0f * M_PI / 180.0;
    sendPacket.TgtStatus = 1;
    sendPacket.posPredictTrackingCount = 40;
    std::vector<uint8_t> data(sizeof(sendPacket));
    memcpy(data.data(), &sendPacket, sizeof(sendPacket));
    serial_data.data = data;

    pub_serial_->publish(serial_data);
  }
};
#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(TestNode)
