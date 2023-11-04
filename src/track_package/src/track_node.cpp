/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-09-04 13:36:18
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-23 00:07:13
 * @FilePath: /Sentry_AutoSystem/src/track_package/src/track_node.cpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe and Liao Yufei, All Rights Reserved.
 */
#include "track_package/track_node.hpp"

namespace rm
{
// tf2::Vector3 toTF2(const geometry_msgs::msg::Point& p)
// {
//   return tf2::Vector3(p.x, p.y, p.z);
// }
// tf2::Vector3 toTF2(const Eigen::Vector3d& p)
// {
//   return tf2::Vector3(p.x(), p.y(), p.z());
// }
// geometry_msgs::msg::Point toGeo(const tf2::Vector3& p)
// {
//   geometry_msgs::msg::Point temp;
//   temp.x = p.x();
//   temp.x = p.y();
//   temp.x = p.z();
//   return temp;
// }
// geometry_msgs::msg::Point toGeo(const Eigen::Vector3d& p)
// {
//   geometry_msgs::msg::Point temp;
//   temp.x = p.x();
//   temp.x = p.y();
//   temp.x = p.z();
//   return temp;
// }
// tf2::Vector3 camera2real(const tf2::Vector3& p)
// {
//   return tf2::Vector3(p.x(), p.z(), p.y());
// }
// tf2::Vector3 getVecN(const tf2::Matrix3x3& RMat)
// {
//   return tf2::Vector3(RMat[0][2], RMat[1][2], RMat[2][2]);
// }

TrackNode::TrackNode(const rclcpp::NodeOptions & options) : Node("track_node", options), autoaim_model([this]() { return this->now().seconds() * 1000.0; })
{
  RCLCPP_INFO(this->get_logger(), "Track start...");
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_transform_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  sub_armors_ = this->create_subscription<autoaim_sys_interfaces::msg::Armors>(
      "/autoaim/armors", rclcpp::SensorDataQoS(),
      std::bind(&TrackNode::armorsCallback, this, std::placeholders::_1));  // Create a subscriber to receive armors
                                                                            // messages.)
  sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/serial/PT_pose", rclcpp::SensorDataQoS(), std::bind(&TrackNode::poseGetCallback, this, std::placeholders::_1));
  pub_pose_ =
      this->create_publisher<geometry_msgs::msg::PoseStamped>("/serial/expect_PT_pose", rclcpp::SensorDataQoS());
  pub_dt_ = this->create_publisher<std_msgs::msg::Float64>("/debug/dt", rclcpp::SensorDataQoS());
}

TrackNode::~TrackNode()
{
}

void TrackNode::armorsCallback(const autoaim_sys_interfaces::msg::Armors::ConstSharedPtr& armors)
{
  if (true == armors->armors.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Armors is empty.");
    return;
  }

  // RCLCPP_INFO(this->get_logger(), "min orientation x: %lf, y: %lf, z: %lf, w: %lf", min_PT_pose->pose.orientation.x,
  // min_PT_pose->pose.orientation.y, min_PT_pose->pose.orientation.z, min_PT_pose->pose.orientation.w); using
  // PoseStampIt = std::deque<geometry_msgs::msg::PoseStamped>::iterator; auto min_PT_pose =
  // std::min_element(PT_pose_deque.begin(), PT_pose_deque.end(),
  //                                           [armors](PoseStampIt t1, PoseStampIt t2)
  //                                           {return abs(static_cast<long>(armors->header.stamp.nanosec) -
  //                                           static_cast<long>(t1->header.stamp.nanosec)) <
  //                                                   abs(static_cast<long>(armors->header.stamp.nanosec) -
  //                                                   static_cast<long>(t2->header.stamp.nanosec));});

  auto min_dist_armor = armors->armors.begin();
  double min_dist = std::numeric_limits<double>::infinity();
  for (auto it = armors->armors.begin(); it != armors->armors.end(); it++)
  {
    const double dist = std::sqrt((it->pose.position.x - min_dist_armor->pose.position.x) *
                                      (it->pose.position.x - min_dist_armor->pose.position.x) +
                                  (it->pose.position.x - min_dist_armor->pose.position.y) *
                                      (it->pose.position.x - min_dist_armor->pose.position.y) +
                                  (it->pose.position.x - min_dist_armor->pose.position.z) *
                                      (it->pose.position.x - min_dist_armor->pose.position.z));
    if (min_dist > dist)
    {
      min_dist_armor = it;
      min_dist = dist;
    }
  }
  geometry_msgs::msg::PoseStamped armor_pose_stamped;
  armor_pose_stamped.header.stamp = armors->header.stamp;
  armor_pose_stamped.header.frame_id = "camera_frame";
  armor_pose_stamped.pose = min_dist_armor->pose;

  // std::this_thread::sleep_for(std::chrono::seconds(4));
  // RCLCPP_INFO(this->get_logger(), "min orientation x: %lf, y: %lf, z: %lf, w: %lf",
  // gimbal2earch.transform.rotation.x, gimbal2earch.transform.rotation.y, gimbal2earch.transform.rotation.z,
  // gimbal2earch.transform.rotation.w); gimbal2earch.transform.rotation.w *= -1.0;
  // tf2_buffer_->setTransform(gimbal2earch, "gimbal2earth");
  geometry_msgs::msg::PoseStamped armor_earth;
  geometry_msgs::msg::TransformStamped camera2gimbal;
  geometry_msgs::msg::TransformStamped gimbal2earth;
  try
  {
    // rclcpp::Time time = armor_pose_stamped.header.stamp;
    // geometry_msgs::msg::PoseStamped armor_gimbal = tf2_buffer_->transform(armor_pose_stamped, "gimbal_frame", time);
    // armor_gimbal.header.stamp = armor_pose_stamped.header.stamp;
    // armor_earth = tf2_buffer_->transform(armor_gimbal, "earth_frame");
    // tran.header.stamp = armor_pose_stamped.header.stamp;
    // RCLCPP_INFO(this->get_logger(), "armors stamp: %d.%d", armors->header.stamp.sec, armors->header.stamp.nanosec);
    // RCLCPP_INFO(this->get_logger(), "PT stamp: %d", armors->header.stamp.sec);
    using std::chrono::operator""ms;
    camera2gimbal = tf2_buffer_->lookupTransform(
        "gimbal_frame", "camera_frame", rclcpp::Time(armors->header.stamp) - rclcpp::Duration(0, 8000000), 2ms);
    gimbal2earth = tf2_buffer_->lookupTransform("earth_frame", "gimbal_frame",
                                                rclcpp::Time(armors->header.stamp) - rclcpp::Duration(0, 8000000), 2ms);
    tf2::doTransform(armor_pose_stamped, armor_earth, camera2gimbal);
    tf2::doTransform(armor_earth, armor_earth, gimbal2earth);

    geometry_msgs::msg::Point position = armor_earth.pose.position;
    geometry_msgs::msg::Quaternion orientation = armor_earth.pose.orientation;
    // RCLCPP_INFO(this->get_logger(), "translation x: %lf, y: %lf, z: %lf", position.x, position.y, position.z);
    // Eigen::Quaterniond q;
    // tf2::fromMsg(q, gimbal2earch.transform.rotation);
    // q.toRotationMatrix();
    // RCLCPP_INFO(this->get_logger(), "rotation x: %lf, y: %lf, z: %lf, w: %lf", orientation.x, orientation.y,
    // orientation.z, orientation.w);
  }
  catch (const tf2::TransformException& ex)
  {
    RCLCPP_WARN(this->get_logger(), "Failed to transform: %s", ex.what());
  }
  // tf2::Transform transform;
  // tf2::fromMsg(min_dist_armor, transform);
  // pose_stamped.pose = tf2_buffer.transform(min_dist_armor, )
  // double position[3] = {armor_earth.pose.position.x, armor_earth.pose.position.y, armor_earth.pose.position.z};
  tf2::Quaternion tf2_q(armor_earth.pose.orientation.x, armor_earth.pose.orientation.y, armor_earth.pose.orientation.z,
                        armor_earth.pose.orientation.w);
  tf2::Matrix3x3 tf_matrix(tf2_q);
  // RCLCPP_WARN(this->get_logger(), "Input Point x: %lf, y: %lf, z: %lf", armor_earth.pose.position.x,
  // armor_earth.pose.position.y, armor_earth.pose.position.z);

  const double position[3] = { armor_earth.pose.position.x, armor_earth.pose.position.y, armor_earth.pose.position.z };
  const double orientation[3] = { tf_matrix[0][2], tf_matrix[1][2], tf_matrix[2][2] };

  const Eigen::Quaterniond E_camera2gimbal(camera2gimbal.transform.rotation.w, camera2gimbal.transform.rotation.x,
                                           camera2gimbal.transform.rotation.y, camera2gimbal.transform.rotation.z);
  const Eigen::Quaterniond Q_gimbal2earth(camera2gimbal.transform.rotation.w, gimbal2earth.transform.rotation.x,
                                          gimbal2earth.transform.rotation.y, gimbal2earth.transform.rotation.z);

  autoaim_model.set_Ccb(E_camera2gimbal.toRotationMatrix());
  // std::clog << "Ccb: \n" << E_camera2gimbal.toRotationMatrix() << std::endl;
  autoaim_model.set_Cbn(Q_gimbal2earth.toRotationMatrix());
  // std::clog << "Cbn: \n" << Q_gimbal2earth.toRotationMatrix() << std::endl;

  const rclcpp::Time now_stamp = this->now();
  const double dt = (now_stamp - last_KLF_stamp).seconds();
  last_KLF_stamp = now_stamp;
  // RCLCPP_INFO(this->get_logger(), "dt: %lf", dt);
  last_position[0] = position[0];
  last_position[1] = position[1];
  last_position[2] = position[2];
  last_orientation[0] = orientation[0];
  last_orientation[1] = orientation[1];
  last_orientation[2] = orientation[2];
  double* out_point = autoaim_model.cvModelUpdate(dt, position, orientation, false);

  // std::clog << "Q: " << autoaim_model.get_Q() << std::endl;
  // std::clog << "z: " << autoaim_model.get_z() << std::endl;
  // std::clog << "K: " << autoaim_model.get_K() << std::endl;
  // std::clog << "P: " << autoaim_model.get_P() << std::endl;
  // std::clog << "H: " << autoaim_model.get_H() << std::endl;
  // std::clog << "PMinus: " << autoaim_model.get_PMinus() << std::endl;
  // std::clog << "R: \n" << autoaim_model.get_R() << std::endl;
  // std::clog << "Rc: \n" << autoaim_model.get_Rc() << std::endl;
  // RCLCPP_INFO(this->get_logger(), "Output Point x: %lf, y: %lf, z: %lf", out_point[2], out_point[3], out_point[4]);
  // RCLCPP_INFO(this->get_logger(), "Output Pitch: %lf, Yaw: %lf", out_point[0], out_point[1]);

  geometry_msgs::msg::PoseStamped out_pose;
  out_pose.pose.position.x = out_point[2];
  out_pose.pose.position.y = out_point[3];
  out_pose.pose.position.z = out_point[4];
  // out_pose.pose.position.x = 0;
  // out_pose.pose.position.y = 0;
  // out_pose.pose.position.z = 0;
  out_pose.header.stamp = armors->header.stamp;
  pub_pose_->publish(out_pose);
  std_msgs::msg::Float64 dt_;
  dt_.data = dt;
  pub_dt_->publish(dt_);
}

void TrackNode::poseGetCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& PT_pose)
{
  geometry_msgs::msg::PoseStamped pose_stamped;
  pose_stamped.header = PT_pose->header;
  pose_stamped.pose = PT_pose->pose;

  // camera -> gimbal
  geometry_msgs::msg::TransformStamped camera2gimbal;
  camera2gimbal.header.stamp = PT_pose->header.stamp;
  // RCLCPP_INFO(this->get_logger(), "Gimbal stamp: %d.%d", camera2gimbal.header.stamp.sec,
  // camera2gimbal.header.stamp.nanosec);
  camera2gimbal.header.frame_id = "camera_frame";
  camera2gimbal.child_frame_id = "gimbal_frame";
  camera2gimbal.transform.translation.x = 0;
  camera2gimbal.transform.translation.y = 0;
  camera2gimbal.transform.translation.z = 0;
  camera2gimbal.transform.rotation.x = 0;
  camera2gimbal.transform.rotation.y = 0;
  camera2gimbal.transform.rotation.z = 0;
  camera2gimbal.transform.rotation.w = 1;
  tf2_buffer_->setTransform(camera2gimbal, "camera2gimbal");

  // gimbal -> earth
  geometry_msgs::msg::TransformStamped gimbal2earth;
  gimbal2earth.header.stamp = PT_pose->header.stamp;
  gimbal2earth.header.frame_id = "gimbal_frame";
  gimbal2earth.child_frame_id = "earth_frame";
  gimbal2earth.transform.translation.x = 0;
  gimbal2earth.transform.translation.y = 0;
  gimbal2earth.transform.translation.z = 0;
  gimbal2earth.transform.rotation = PT_pose->pose.orientation;

  // gimbal2earth.transform.rotation.w *= -1.0;
  tf2_buffer_->setTransform(gimbal2earth, "gimbal2earth");

  double position[3] = { last_position[0], last_position[1], last_position[2] };
  double orientation[3] = { last_orientation[0], last_orientation[1], last_orientation[2] };

  const Eigen::Quaterniond E_camera2gimbal(camera2gimbal.transform.rotation.w, camera2gimbal.transform.rotation.x,
                                           camera2gimbal.transform.rotation.y, camera2gimbal.transform.rotation.z);
  const Eigen::Quaterniond Q_gimbal2earth(camera2gimbal.transform.rotation.w, gimbal2earth.transform.rotation.x,
                                          gimbal2earth.transform.rotation.y, gimbal2earth.transform.rotation.z);

  autoaim_model.set_Ccb(E_camera2gimbal.toRotationMatrix());
  // std::clog << "Ccb: \n" << E_camera2gimbal.toRotationMatrix() << std::endl;
  autoaim_model.set_Cbn(Q_gimbal2earth.toRotationMatrix());
  // std::clog << "Cbn: \n" << Q_gimbal2earth.toRotationMatrix() << std::endl;

  const rclcpp::Time now_stamp = this->now();
  const double dt = (now_stamp - last_KLF_stamp).seconds();
  last_KLF_stamp = now_stamp;
  // RCLCPP_INFO(this->get_logger(), "dt: %lf", dt);
  // RCLCPP_WARN(this->get_logger(), "Input x: %lf, y: %lf, z: %lf", position[0], position[1], position[2]);
  double* out_point = autoaim_model.cvModelUpdate(dt, position, orientation, true);

  // std::clog << "Q: " << autoaim_model.get_Q() << std::endl;
  // std::clog << "z: " << autoaim_model.get_z() << std::endl;
  // std::clog << "K: " << autoaim_model.get_K() << std::endl;
  // std::clog << "P: " << autoaim_model.get_P() << std::endl;
  // std::clog << "H: " << autoaim_model.get_H() << std::endl;
  // std::clog << "PMinus: " << autoaim_model.get_PMinus() << std::endl;
  // std::clog << "R: \n" << autoaim_model.get_R() << std::endl;
  // std::clog << "Rc: \n" << autoaim_model.get_Rc() << std::endl;
  // RCLCPP_INFO(this->get_logger(), "Output Point x: %lf, y: %lf, z: %lf", out_point[2], out_point[3], out_point[4]);
  // RCLCPP_INFO(this->get_logger(), "Output Pitch: %lf, Yaw: %lf", out_point[0], out_point[1]);

  geometry_msgs::msg::PoseStamped out_pose;
  out_pose.pose.position.x = out_point[2];
  out_pose.pose.position.y = out_point[3];
  out_pose.pose.position.z = out_point[4];
  // out_pose.pose.position.x = 0;
  // out_pose.pose.position.y = 0;
  // out_pose.pose.position.z = 0;
  out_pose.header.stamp = PT_pose->header.stamp;
  pub_pose_->publish(out_pose);

  // rclcpp::sleep_for(std::chrono::seconds(100));
}
}  // namespace rm

//int main(int argc, char** argv)
//{
//  rclcpp::init(argc, argv);
//  rclcpp::spin(std::make_shared<rm::TrackNode>());
//  rclcpp::shutdown();
//
//  return 0;
//}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::TrackNode)
