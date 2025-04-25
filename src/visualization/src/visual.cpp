#include <rclcpp/rclcpp.hpp>
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <ranges>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rm
{
class Visual : public rclcpp::Node
{
private:
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_cv_model_marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_spin_model_marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_outpost_model_marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_odom_marker_array_;  

  rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr                   sub_odom_tracked_units_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedUnits>::SharedPtr         sub_tracker_units_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr sub_tracker_spinning_units_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr sub_tracker_outpost_spinning_units_;
public:
  explicit Visual(const rclcpp::NodeOptions& options)
  : Node("SimModel", options)
  {
    RCLCPP_INFO(get_logger(), "Visual Node Started...");
    
    pub_odom_marker_array_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/visualization/odom/marker_array",
      rclcpp::SensorDataQoS());

    pub_cv_model_marker_array_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/visualization/cv_model/marker_array",
      rclcpp::SensorDataQoS());

    pub_spin_model_marker_array_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/visualization/spin_model/marker_array",
      rclcpp::SensorDataQoS());

    pub_outpost_model_marker_array_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/visualization/outpost_model/marker_array",
      rclcpp::SensorDataQoS());
    
    sub_odom_tracked_units_ = create_subscription<autoaim_sys_interfaces::msg::Units>(
      "/autoaim/odom/units",
      rclcpp::SensorDataQoS(),
      [this](const autoaim_sys_interfaces::msg::Units::SharedPtr odom_units){
        visualization_msgs::msg::MarkerArray marker_array;
        for (auto it = odom_units->units.cbegin();
             it != odom_units->units.cend(); ++it)
        {
          const auto index = std::distance(odom_units->units.cbegin(), it);
          const auto& unit = *it;

          for (auto armor_it = unit.armors.cbegin();
               armor_it != unit.armors.cend(); ++armor_it)
          {
            const auto armor_index = std::distance(unit.armors.cbegin(), armor_it);
            const auto& armor = *armor_it;

            visualization_msgs::msg::Marker armor_marker;

            armor_marker.header.frame_id = odom_units->header.frame_id;
            armor_marker.header.stamp = odom_units->header.stamp;
            armor_marker.ns = "odom_units_armor";
            armor_marker.id = index*3 + armor_index;
            armor_marker.type = visualization_msgs::msg::Marker::CUBE;
            armor_marker.action = visualization_msgs::msg::Marker::ADD;
            armor_marker.pose = armor.pose;

            armor_marker.scale.x = 0.05;
            armor_marker.scale.y = 0.135;
            armor_marker.scale.z = 0.125;
            armor_marker.color.r = 1.0f;
            armor_marker.color.g = 0.0f;
            armor_marker.color.b = 0.0f;
            armor_marker.color.a = 1.0f;
            armor_marker.lifetime = rclcpp::Duration(1, 0);

            visualization_msgs::msg::Marker text_marker;
            text_marker.header.frame_id = odom_units->header.frame_id;
            text_marker.header.stamp = odom_units->header.stamp;
            text_marker.ns = "text_units_units";
            text_marker.id = index*3 + armor_index;
            text_marker.text = std::to_string(index);
            text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            text_marker.action = visualization_msgs::msg::Marker::ADD;
            text_marker.pose = armor.pose;
            text_marker.pose.position.z += 0.2;
            text_marker.scale.x = 0.1;
            text_marker.scale.y = 0.1;
            text_marker.scale.z = 0.1;
            text_marker.color.r = 1.0f;
            text_marker.color.g = 1.0f;
            text_marker.color.b = 1.0f;
            text_marker.color.a = 1.0f;
            text_marker.lifetime = rclcpp::Duration(1, 0);
            marker_array.markers.push_back(text_marker);


            marker_array.markers.push_back(armor_marker);
          }

          pub_odom_marker_array_->publish(marker_array);
        }
      }
    );

    sub_tracker_units_ = create_subscription<autoaim_sys_interfaces::msg::TrackedUnits>(
      "/tracker/cv_model/odom_tracked_units",
      rclcpp::SensorDataQoS(),
      [this](const autoaim_sys_interfaces::msg::TrackedUnits::SharedPtr tracker_units) {
        visualization_msgs::msg::MarkerArray marker_array;
        for (auto it = tracker_units->tracked_units.cbegin();
             it != tracker_units->tracked_units.cend(); ++it)
        {
          const auto index = std::distance(tracker_units->tracked_units.cbegin(), it);
          const auto& unit = *it;
          
          visualization_msgs::msg::Marker text_marker;
          text_marker.header.frame_id = tracker_units->header.frame_id;
          text_marker.header.stamp = tracker_units->header.stamp;
          text_marker.ns = "text_spin_tracked_units";
          text_marker.id = index;
          text_marker.text = std::to_string(index);
          text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
          text_marker.action = visualization_msgs::msg::Marker::ADD;
          text_marker.pose.position.x = unit.tracked_armor.target_state.x;
          text_marker.pose.position.y = unit.tracked_armor.target_state.y;
          text_marker.pose.position.z = unit.tracked_armor.target_state.z + 0.2;
          text_marker.scale.x = 0.1;
          text_marker.scale.y = 0.1;
          text_marker.scale.z = 0.1;
          text_marker.color.r = 1.0f;
          text_marker.color.g = 1.0f;
          text_marker.color.b = 1.0f;
          text_marker.color.a = 1.0f;
          text_marker.lifetime = rclcpp::Duration(1, 0);
          marker_array.markers.push_back(text_marker);

          visualization_msgs::msg::Marker marker;
          marker.header.frame_id = tracker_units->header.frame_id;
          marker.header.stamp = tracker_units->header.stamp;
          marker.ns = "tracked_units";
          marker.text = std::to_string(index);
          marker.id = index;
          marker.type = visualization_msgs::msg::Marker::SPHERE;
          marker.action = visualization_msgs::msg::Marker::ADD;
          marker.pose.position.x = unit.tracked_armor.target_state.x;
          marker.pose.position.y = unit.tracked_armor.target_state.y;
          marker.pose.position.z = unit.tracked_armor.target_state.z;
          marker.scale.x = 0.1;
          marker.scale.y = 0.1;
          marker.scale.z = 0.1;
          marker.color.r = 0.0f;
          marker.color.g = 1.0f;
          marker.color.b = 0.0f;
          marker.color.a = 1.0f;
          marker.lifetime = rclcpp::Duration(1, 0);

          visualization_msgs::msg::Marker marker_v;
          marker_v.header.frame_id = tracker_units->header.frame_id;
          marker_v.header.stamp = tracker_units->header.stamp;
          marker_v.ns = "tracked_units_v";
          marker_v.id = index;
          marker_v.type = visualization_msgs::msg::Marker::ARROW;
          marker_v.action = visualization_msgs::msg::Marker::ADD;
          geometry_msgs::msg::Point p1;
          p1.x = unit.tracked_armor.target_state.x;
          p1.y = unit.tracked_armor.target_state.y;
          p1.z = unit.tracked_armor.target_state.z;
          geometry_msgs::msg::Point p2;
          p2.x = unit.tracked_armor.target_state.x + 0.1*unit.tracked_armor.target_state.dx;
          p2.y = unit.tracked_armor.target_state.y + 0.1*unit.tracked_armor.target_state.dy;
          p2.z = unit.tracked_armor.target_state.z + 0.1*unit.tracked_armor.target_state.dz;
          marker_v.points.push_back(p1);
          marker_v.points.push_back(p2);
          marker_v.scale.x = 0.02;
          marker_v.scale.y = 0.05;
          marker_v.scale.z = 0.0;
          marker_v.color.r = 1.0f;
          marker_v.color.g = 1.0f;
          marker_v.color.b = 0.0f;
          marker_v.color.a = 1.0f;
          marker_v.lifetime = rclcpp::Duration(1, 0);

          marker_array.markers.push_back(marker_v);
          marker_array.markers.push_back(marker);
        }
        pub_cv_model_marker_array_->publish(marker_array);
      });
    
    sub_tracker_spinning_units_ = create_subscription<autoaim_sys_interfaces::msg::TrackedSpinningUnits>(
      "/tracker/normal_spinning_model/odom_tracked_units",
      rclcpp::SensorDataQoS(),
      [this](const autoaim_sys_interfaces::msg::TrackedSpinningUnits::SharedPtr tracked_units){
        visualization_msgs::msg::MarkerArray marker_array;
        for (auto it = tracked_units->tracked_units.cbegin();
             it != tracked_units->tracked_units.cend(); ++it)
        {
          const auto index = std::distance(tracked_units->tracked_units.cbegin(), it);
          const auto& unit = *it;
          
          visualization_msgs::msg::Marker text_marker;
          text_marker.header.frame_id = unit.header.frame_id;
          text_marker.header.stamp = unit.header.stamp;
          text_marker.ns = "text_spin_tracked_units";
          text_marker.id = index;
          text_marker.text = std::to_string(index);
          text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
          text_marker.action = visualization_msgs::msg::Marker::ADD;
          text_marker.pose.position.x = unit.spinning_state.center_x;
          text_marker.pose.position.y = unit.spinning_state.center_y;
          text_marker.pose.position.z = unit.spinning_state.center_z + 0.2;
          text_marker.scale.x = 0.1;
          text_marker.scale.y = 0.1;
          text_marker.scale.z = 0.1;
          text_marker.color.r = 1.0f;
          text_marker.color.g = 1.0f;
          text_marker.color.b = 1.0f;
          text_marker.color.a = 1.0f;
          text_marker.lifetime = rclcpp::Duration(1, 0);
          marker_array.markers.push_back(text_marker);

          visualization_msgs::msg::Marker center_marker;
          center_marker.header.frame_id = unit.header.frame_id;
          center_marker.header.stamp = unit.header.stamp;
          center_marker.ns = "spin_tracked_units";
          center_marker.text = std::to_string(index);
          center_marker.id = index;
          center_marker.type = visualization_msgs::msg::Marker::SPHERE;
          center_marker.action = visualization_msgs::msg::Marker::ADD;
          center_marker.pose.position.x = unit.spinning_state.center_x;
          center_marker.pose.position.y = unit.spinning_state.center_y;
          center_marker.pose.position.z = unit.spinning_state.center_z;
          center_marker.scale.x = 0.1;
          center_marker.scale.y = 0.1;
          center_marker.scale.z = 0.1;
          center_marker.color.r = 0.0f;
          center_marker.color.g = 1.0f;
          center_marker.color.b = 0.0f;
          center_marker.color.a = 1.0f;
          center_marker.lifetime = rclcpp::Duration(1, 0);

          visualization_msgs::msg::Marker center_marker_v;
          center_marker_v.header.frame_id = unit.header.frame_id;
          center_marker_v.header.stamp = unit.header.stamp;
          center_marker_v.ns = "spin_tracked_units_v";
          center_marker_v.id = index;
          center_marker_v.type = visualization_msgs::msg::Marker::ARROW;
          center_marker_v.action = visualization_msgs::msg::Marker::ADD;
          geometry_msgs::msg::Point p1;
          p1.x = unit.spinning_state.center_x;
          p1.y = unit.spinning_state.center_y;
          p1.z = unit.spinning_state.center_z;
          geometry_msgs::msg::Point p2;
          p2.x = unit.spinning_state.center_x + unit.spinning_state.center_dx;
          p2.y = unit.spinning_state.center_y + unit.spinning_state.center_dy;
          p2.z = unit.spinning_state.center_z + unit.spinning_state.center_dz;
          center_marker_v.points.push_back(p1);
          center_marker_v.points.push_back(p2);
          center_marker_v.scale.x = 0.02;
          center_marker_v.scale.y = 0.05;
          center_marker_v.scale.z = 0.0;
          center_marker_v.color.r = 1.0f;
          center_marker_v.color.g = 1.0f;
          center_marker_v.color.b = 0.0f;
          center_marker_v.color.a = 1.0f;
          center_marker_v.lifetime = rclcpp::Duration(1, 0);
          
          for (size_t i = 0; i < 4; i++)
          {
            visualization_msgs::msg::Marker armor_marker;

            const double r = i % 2 == 0 ? unit.spinning_state.r1 : unit.spinning_state.r2;
            const double theta = unit.spinning_state.theta + i * M_PI / 2.0;
            const double z = i % 2 == 0 ? unit.spinning_state.z1 : unit.spinning_state.z2;


            armor_marker.header.frame_id = unit.header.frame_id;
            armor_marker.header.stamp = unit.header.stamp;
            armor_marker.ns = "spin_tracked_units_armor";
            armor_marker.id = index*4 + i;
            armor_marker.type = visualization_msgs::msg::Marker::CUBE;
            armor_marker.action = visualization_msgs::msg::Marker::ADD;
            armor_marker.pose.position.x = unit.spinning_state.center_x - r * std::cos(theta);
            armor_marker.pose.position.y = unit.spinning_state.center_y - r * std::sin(theta);
            armor_marker.pose.position.z = z;
            geometry_msgs::msg::Quaternion q;
            tf2::Quaternion q_tf;
            q_tf.setRPY(0, 15./180.*M_PI, theta);
            q_tf.normalize();
            q = tf2::toMsg(q_tf);
            armor_marker.pose.orientation = q;

            armor_marker.scale.x = 0.05;
            armor_marker.scale.y = 0.135;
            armor_marker.scale.z = 0.125;
            armor_marker.color.r = 1.0f;
            armor_marker.color.g = 1.0f;
            armor_marker.color.b = 0.0f;
            armor_marker.color.a = 1.0f;
            armor_marker.lifetime = rclcpp::Duration(1, 0);

            marker_array.markers.push_back(armor_marker);
          }
          
          
          marker_array.markers.push_back(center_marker);
          marker_array.markers.push_back(center_marker_v);
        }
        pub_spin_model_marker_array_->publish(marker_array);
      }
    );

    sub_tracker_outpost_spinning_units_ = create_subscription<autoaim_sys_interfaces::msg::TrackedSpinningUnits>(
      "/tracker/outpost_spinning_model/odom_tracked_units",
      rclcpp::SensorDataQoS(),
      [this](const autoaim_sys_interfaces::msg::TrackedSpinningUnits::SharedPtr tracked_units){
        visualization_msgs::msg::MarkerArray marker_array;
        for (auto it = tracked_units->tracked_units.cbegin();
             it != tracked_units->tracked_units.cend(); ++it)
        {
          const auto index = std::distance(tracked_units->tracked_units.cbegin(), it);
          const auto& unit = *it;
          
          visualization_msgs::msg::Marker text_marker;
          text_marker.header.frame_id = unit.header.frame_id;
          text_marker.header.stamp = unit.header.stamp;
          text_marker.ns = "text_outpost_tracked_units";
          text_marker.id = index;
          text_marker.text = std::to_string(index);
          text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
          text_marker.action = visualization_msgs::msg::Marker::ADD;
          text_marker.pose.position.x = unit.spinning_state.center_x;
          text_marker.pose.position.y = unit.spinning_state.center_y;
          text_marker.pose.position.z = unit.spinning_state.center_z + 0.2;
          text_marker.scale.x = 0.1;
          text_marker.scale.y = 0.1;
          text_marker.scale.z = 0.1;
          text_marker.color.r = 1.0f;
          text_marker.color.g = 1.0f;
          text_marker.color.b = 1.0f;
          text_marker.color.a = 1.0f;
          text_marker.lifetime = rclcpp::Duration(1, 0);
          marker_array.markers.push_back(text_marker);

          visualization_msgs::msg::Marker center_marker;
          center_marker.header.frame_id = unit.header.frame_id;
          center_marker.header.stamp = unit.header.stamp;
          center_marker.ns = "outpost_tracked_units";
          center_marker.text = std::to_string(index);
          center_marker.id = index;
          center_marker.type = visualization_msgs::msg::Marker::SPHERE;
          center_marker.action = visualization_msgs::msg::Marker::ADD;
          center_marker.pose.position.x = unit.spinning_state.center_x;
          center_marker.pose.position.y = unit.spinning_state.center_y;
          center_marker.pose.position.z = unit.spinning_state.center_z;
          center_marker.scale.x = 0.1;
          center_marker.scale.y = 0.1;
          center_marker.scale.z = 0.1;
          center_marker.color.r = 0.0f;
          center_marker.color.g = 1.0f;
          center_marker.color.b = 0.0f;
          center_marker.color.a = 1.0f;
          center_marker.lifetime = rclcpp::Duration(1, 0);

          visualization_msgs::msg::Marker center_marker_v;
          center_marker_v.header.frame_id = unit.header.frame_id;
          center_marker_v.header.stamp = unit.header.stamp;
          center_marker_v.ns = "outpost_tracked_units_v";
          center_marker_v.id = index;
          center_marker_v.type = visualization_msgs::msg::Marker::ARROW;
          center_marker_v.action = visualization_msgs::msg::Marker::ADD;
          geometry_msgs::msg::Point p1;
          p1.x = unit.spinning_state.center_x;
          p1.y = unit.spinning_state.center_y;
          p1.z = unit.spinning_state.center_z;
          geometry_msgs::msg::Point p2;
          p2.x = unit.spinning_state.center_x + unit.spinning_state.center_dx;
          p2.y = unit.spinning_state.center_y + unit.spinning_state.center_dy;
          p2.z = unit.spinning_state.center_z + unit.spinning_state.center_dz;
          center_marker_v.points.push_back(p1);
          center_marker_v.points.push_back(p2);
          center_marker_v.scale.x = 0.02;
          center_marker_v.scale.y = 0.05;
          center_marker_v.scale.z = 0.0;
          center_marker_v.color.r = 1.0f;
          center_marker_v.color.g = 1.0f;
          center_marker_v.color.b = 0.0f;
          center_marker_v.color.a = 1.0f;
          center_marker_v.lifetime = rclcpp::Duration(1, 0);
          
          for (size_t i = 0; i < 3; i++)
          {
            visualization_msgs::msg::Marker armor_marker;

            const double r = unit.spinning_state.r1;
            const double theta = unit.spinning_state.theta + i * M_PI * 2.0 / 3.0;
            const double z = unit.spinning_state.center_z;


            armor_marker.header.frame_id = unit.header.frame_id;
            armor_marker.header.stamp = unit.header.stamp;
            armor_marker.ns = "outpost_tracked_units_armor";
            armor_marker.id = index*3 + i;
            armor_marker.type = visualization_msgs::msg::Marker::CUBE;
            armor_marker.action = visualization_msgs::msg::Marker::ADD;
            armor_marker.pose.position.x = unit.spinning_state.center_x - r * std::cos(theta);
            armor_marker.pose.position.y = unit.spinning_state.center_y - r * std::sin(theta);
            armor_marker.pose.position.z = z;
            geometry_msgs::msg::Quaternion q;
            tf2::Quaternion q_tf;
            q_tf.setRPY(0, -15./180.*M_PI, theta);
            q_tf.normalize();
            q = tf2::toMsg(q_tf);
            armor_marker.pose.orientation = q;

            armor_marker.scale.x = 0.05;
            armor_marker.scale.y = 0.135;
            armor_marker.scale.z = 0.125;
            armor_marker.color.r = 1.0f;
            armor_marker.color.g = 1.0f;
            armor_marker.color.b = 0.0f;
            armor_marker.color.a = 1.0f;
            armor_marker.lifetime = rclcpp::Duration(1, 0);

            marker_array.markers.push_back(armor_marker);
          }
          
          
          marker_array.markers.push_back(center_marker);
          marker_array.markers.push_back(center_marker_v);
        }
        pub_outpost_model_marker_array_->publish(marker_array);
      }
    );
  }
};

} // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::Visual)
