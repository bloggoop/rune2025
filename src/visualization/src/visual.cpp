#include <rclcpp/rclcpp.hpp>
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/fire_control_debug.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"
#include "std_msgs/msg/float64.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <optional>
#include <ranges>
#include <sstream>
#include <vector>
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rm
{
class Visual : public rclcpp::Node
{
private:
  struct BallisticSample
  {
    std::vector<geometry_msgs::msg::Point> points;
    std::optional<double> hit_time;
  };

  struct SelectedArmorInfo
  {
    autoaim_sys_interfaces::msg::TrackedSpinningUnit unit;
    int armor_id{};
    geometry_msgs::msg::Point current_point;
  };

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_cv_model_marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_spin_model_marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_outpost_model_marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_odom_marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_gimbal_marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr                 pub_ballistic_marker_array_;

  rclcpp::Subscription<autoaim_sys_interfaces::msg::Units>::SharedPtr                   sub_odom_tracked_units_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedUnits>::SharedPtr         sub_tracker_units_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr sub_tracker_spinning_units_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr sub_tracker_outpost_spinning_units_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr                            sub_mpc_yaw_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr                            sub_mpc_pitch_;
  rclcpp::Subscription<autoaim_sys_interfaces::msg::FireControlDebug>::SharedPtr     sub_fire_control_debug_;
  rclcpp::TimerBase::SharedPtr                                                       gimbal_visual_timer_;
  std::shared_ptr<tf2_ros::Buffer>                                                   tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener>                                        tf2_listener_;
  std::string                                                                        gimbal_parent_frame_;
  std::string                                                                        gimbal_child_frame_;
  std::string                                                                        ballistic_parent_frame_;
  std::string                                                                        ballistic_gimbal_frame_;
  double                                                                             ballistic_bullet_speed_{28.0};
  double                                                                             ballistic_dt_{0.01};
  double                                                                             ballistic_max_time_{3.0};
  double                                                                             ballistic_ground_z_{0.0};
  int                                                                                ballistic_max_points_{300};
  double                                                                             ballistic_bullet_mass_{0.0032};
  double                                                                             ballistic_bullet_radius_{0.0085};
  double                                                                             ballistic_gravity_{9.794};
  double                                                                             ballistic_rho_{1.169};
  double                                                                             ballistic_drag_mu_{0.47};
  double                                                                             ballistic_hit_radius_{0.08};
  std::optional<double>                                                              latest_mpc_yaw_deg_;
  std::optional<double>                                                              latest_mpc_pitch_deg_;
  std::optional<geometry_msgs::msg::Point>                                           latest_aim_point_;
  std::optional<int>                                                                 latest_aim_shoot_id_;
  std::optional<bool>                                                                latest_allow_shoot_;
  std::optional<autoaim_sys_interfaces::msg::TrackedSpinningUnits>                   latest_spinning_units_;
  rclcpp::Time                                                                       latest_mpc_yaw_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time                                                                       latest_mpc_pitch_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time                                                                       latest_aim_point_stamp_{0, 0, RCL_ROS_TIME};
  bool                                                                               ballistic_markers_visible_{false};

  static double deg2rad(const double deg)
  {
    return deg * M_PI / 180.0;
  }

  static double rad2deg(const double rad)
  {
    return rad * 180.0 / M_PI;
  }

  geometry_msgs::msg::Point makePoint(const double x, const double y, const double z) const
  {
    geometry_msgs::msg::Point point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
  }

  static double squaredDistance(
    const geometry_msgs::msg::Point& a,
    const geometry_msgs::msg::Point& b)
  {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return dx * dx + dy * dy + dz * dz;
  }

  static double squaredDistanceToSegment(
    const geometry_msgs::msg::Point& point,
    const geometry_msgs::msg::Point& seg_start,
    const geometry_msgs::msg::Point& seg_end)
  {
    const double vx = seg_end.x - seg_start.x;
    const double vy = seg_end.y - seg_start.y;
    const double vz = seg_end.z - seg_start.z;
    const double wx = point.x - seg_start.x;
    const double wy = point.y - seg_start.y;
    const double wz = point.z - seg_start.z;
    const double seg_len_sq = vx * vx + vy * vy + vz * vz;
    if (seg_len_sq <= 1e-12)
    {
      return squaredDistance(point, seg_start);
    }

    const double t = std::clamp((vx * wx + vy * wy + vz * wz) / seg_len_sq, 0.0, 1.0);
    geometry_msgs::msg::Point projection;
    projection.x = seg_start.x + t * vx;
    projection.y = seg_start.y + t * vy;
    projection.z = seg_start.z + t * vz;
    return squaredDistance(point, projection);
  }

  std::optional<geometry_msgs::msg::TransformStamped> lookupTransform(
    const std::string& parent_frame,
    const std::string& child_frame)
  {
    try
    {
      return tf2_buffer_->lookupTransform(parent_frame, child_frame, tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
      RCLCPP_DEBUG_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Failed to lookup transform %s -> %s: %s",
        parent_frame.c_str(),
        child_frame.c_str(),
        ex.what());
      return std::nullopt;
    }
  }

  BallisticSample sampleBallisticTrajectory(
    const geometry_msgs::msg::TransformStamped& tf,
    const double yaw,
    const double pitch,
    const std::optional<geometry_msgs::msg::Point>& aim_point = std::nullopt) const
  {
    BallisticSample sample;
    sample.points.reserve(static_cast<size_t>(std::max(2, ballistic_max_points_)));

    double x = tf.transform.translation.x;
    double y = tf.transform.translation.y;
    double z = tf.transform.translation.z;
    double vx = ballistic_bullet_speed_ * std::cos(pitch) * std::cos(yaw);
    double vy = ballistic_bullet_speed_ * std::cos(pitch) * std::sin(yaw);
    double vz = ballistic_bullet_speed_ * std::sin(pitch);

    const double area = M_PI * ballistic_bullet_radius_ * ballistic_bullet_radius_;
    const double drag_force_k = 0.5 * ballistic_rho_ * area * ballistic_drag_mu_;

    sample.points.push_back(makePoint(x, y, z));
    const double hit_radius_sq = ballistic_hit_radius_ * ballistic_hit_radius_;
    for (int i = 0; i < ballistic_max_points_; ++i)
    {
      const auto prev_point = sample.points.back();
      const double speed = std::sqrt(vx * vx + vy * vy + vz * vz);
      const double drag_acc_k = drag_force_k * speed / ballistic_bullet_mass_;
      const double ax = -drag_acc_k * vx;
      const double ay = -drag_acc_k * vy;
      const double az = -ballistic_gravity_ - drag_acc_k * vz;

      x += vx * ballistic_dt_;
      y += vy * ballistic_dt_;
      z += vz * ballistic_dt_;
      vx += ax * ballistic_dt_;
      vy += ay * ballistic_dt_;
      vz += az * ballistic_dt_;

      const auto current_point = makePoint(x, y, z);
      if (aim_point.has_value())
      {
        if (squaredDistance(*aim_point, current_point) <= hit_radius_sq ||
            squaredDistanceToSegment(*aim_point, prev_point, current_point) <= hit_radius_sq)
        {
          sample.points.push_back(*aim_point);
          sample.hit_time = ballistic_dt_ * static_cast<double>(i + 1);
          break;
        }
      }

      sample.points.push_back(current_point);

      const double t = ballistic_dt_ * static_cast<double>(i + 1);
      if (z <= ballistic_ground_z_ || t >= ballistic_max_time_)
      {
        break;
      }
    }

    return sample;
  }

  std::optional<SelectedArmorInfo> getCurrentSelectedArmor() const
  {
    if (!latest_spinning_units_.has_value() || !latest_aim_point_.has_value())
    {
      return std::nullopt;
    }

    const auto& aim_point = *latest_aim_point_;
    const auto& tracked_units = latest_spinning_units_->tracked_units;
    double min_dist_sq = std::numeric_limits<double>::infinity();
    std::optional<SelectedArmorInfo> selected_armor;

    for (const auto& unit : tracked_units)
    {
      if (!unit.is_tracked)
      {
        continue;
      }

      const auto& s = unit.spinning_state;
      for (int armor_id = 0; armor_id < 4; ++armor_id)
      {
        if (latest_aim_shoot_id_.has_value() && armor_id != *latest_aim_shoot_id_)
        {
          continue;
        }

        const double r = armor_id % 2 == 0 ? s.r1 : s.r2;
        const double z = armor_id % 2 == 0 ? s.z1 : s.z2;
        const double theta = s.theta + armor_id * M_PI / 2.0;
        const auto armor_point = makePoint(
          s.center_x - r * std::cos(theta),
          s.center_y - r * std::sin(theta),
          z);
        const double dist_sq = squaredDistance(armor_point, aim_point);
        if (dist_sq < min_dist_sq)
        {
          min_dist_sq = dist_sq;
          selected_armor = SelectedArmorInfo{unit, armor_id, armor_point};
        }
      }
    }

    return selected_armor;
  }

  autoaim_sys_interfaces::msg::SpinningState predictHitState(
    const autoaim_sys_interfaces::msg::SpinningState& current_state,
    const double dt) const
  {
    auto hit_state = current_state;
    hit_state.center_x += hit_state.center_dx * dt;
    hit_state.center_y += hit_state.center_dy * dt;
    hit_state.center_z += hit_state.center_dz * dt;
    hit_state.theta = std::atan2(std::sin(hit_state.theta + hit_state.dtheta * dt), std::cos(hit_state.theta + hit_state.dtheta * dt));
    return hit_state;
  }

  void hideBallisticMarkers()
  {
    if (!ballistic_markers_visible_)
    {
      return;
    }

    visualization_msgs::msg::MarkerArray marker_array;
    const std::array<std::pair<const char*, int>, 12> markers_to_delete{{
      {"ballistic_line", 0},
      {"ballistic_start", 1},
      {"ballistic_end", 2},
      {"ballistic_text", 3},
      {"ballistic_aim", 4},
      {"ballistic_current_armor", 5},
      {"ballistic_aim_delta", 6},
      {"ballistic_hit_unit_center", 7},
      {"ballistic_hit_unit_armor", 8},
      {"ballistic_hit_unit_armor", 9},
      {"ballistic_hit_unit_armor", 10},
      {"ballistic_hit_unit_armor", 11},
    }};

    for (const auto& [ns, id] : markers_to_delete)
    {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = ballistic_parent_frame_;
      marker.header.stamp = now();
      marker.ns = ns;
      marker.id = id;
      marker.action = visualization_msgs::msg::Marker::DELETE;
      marker_array.markers.push_back(marker);
    }

    pub_ballistic_marker_array_->publish(marker_array);
    ballistic_markers_visible_ = false;
  }

  void publishBallisticMarkers()
  {
    if (latest_allow_shoot_.has_value() && !*latest_allow_shoot_)
    {
      hideBallisticMarkers();
      return;
    }

    if (!latest_mpc_yaw_deg_.has_value() || !latest_mpc_pitch_deg_.has_value())
    {
      return;
    }

    const auto tf = lookupTransform(ballistic_parent_frame_, ballistic_gimbal_frame_);
    if (!tf.has_value())
    {
      return;
    }

    const double pitch = deg2rad(*latest_mpc_pitch_deg_);
    BallisticSample ballistic_sample;
    if (latest_aim_point_.has_value())
    {
      const double yaw = std::atan2(
        latest_aim_point_->y - tf->transform.translation.y,
        latest_aim_point_->x - tf->transform.translation.x);
      ballistic_sample = sampleBallisticTrajectory(*tf, yaw, pitch, latest_aim_point_);
    }
    else
    {
      const double yaw = deg2rad(*latest_mpc_yaw_deg_);
      ballistic_sample = sampleBallisticTrajectory(*tf, yaw, pitch);
    }
    const auto& points = ballistic_sample.points;
    if (points.size() < 2)
    {
      return;
    }

    visualization_msgs::msg::MarkerArray marker_array;
    const auto current_armor = getCurrentSelectedArmor();

    visualization_msgs::msg::Marker line_marker;
    line_marker.header = tf->header;
    line_marker.ns = "ballistic_line";
    line_marker.id = 0;
    line_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line_marker.action = visualization_msgs::msg::Marker::ADD;
    line_marker.scale.x = 0.03;
    line_marker.color.r = 0.2f;
    line_marker.color.g = 1.0f;
    line_marker.color.b = 1.0f;
    line_marker.color.a = 1.0f;
    line_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
    line_marker.points = points;
    marker_array.markers.push_back(line_marker);

    visualization_msgs::msg::Marker start_marker;
    start_marker.header = tf->header;
    start_marker.ns = "ballistic_start";
    start_marker.id = 1;
    start_marker.type = visualization_msgs::msg::Marker::SPHERE;
    start_marker.action = visualization_msgs::msg::Marker::ADD;
    start_marker.pose.position = points.front();
    start_marker.pose.orientation.w = 1.0;
    start_marker.scale.x = 0.06;
    start_marker.scale.y = 0.06;
    start_marker.scale.z = 0.06;
    start_marker.color.r = 1.0f;
    start_marker.color.g = 0.8f;
    start_marker.color.b = 0.1f;
    start_marker.color.a = 1.0f;
    start_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
    marker_array.markers.push_back(start_marker);

    visualization_msgs::msg::Marker end_marker = start_marker;
    end_marker.ns = "ballistic_end";
    end_marker.id = 2;
    end_marker.pose.position = points.back();
    end_marker.color.r = 1.0f;
    end_marker.color.g = 0.1f;
    end_marker.color.b = 0.1f;
    marker_array.markers.push_back(end_marker);

    if (latest_aim_point_.has_value())
    {
      visualization_msgs::msg::Marker aim_marker = end_marker;
      aim_marker.ns = "ballistic_aim";
      aim_marker.id = 4;
      aim_marker.pose.position = *latest_aim_point_;
      aim_marker.scale.x = 0.08;
      aim_marker.scale.y = 0.08;
      aim_marker.scale.z = 0.08;
      aim_marker.color.r = 0.2f;
      aim_marker.color.g = 1.0f;
      aim_marker.color.b = 0.2f;
      marker_array.markers.push_back(aim_marker);
    }

    if (current_armor.has_value())
    {
      visualization_msgs::msg::Marker current_armor_marker = end_marker;
      current_armor_marker.ns = "ballistic_current_armor";
      current_armor_marker.id = 5;
      current_armor_marker.pose.position = current_armor->current_point;
      current_armor_marker.scale.x = 0.08;
      current_armor_marker.scale.y = 0.08;
      current_armor_marker.scale.z = 0.08;
      current_armor_marker.color.r = 1.0f;
      current_armor_marker.color.g = 1.0f;
      current_armor_marker.color.b = 0.0f;
      marker_array.markers.push_back(current_armor_marker);

      if (latest_aim_point_.has_value())
      {
        visualization_msgs::msg::Marker delta_marker;
        delta_marker.header = tf->header;
        delta_marker.ns = "ballistic_aim_delta";
        delta_marker.id = 6;
        delta_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        delta_marker.action = visualization_msgs::msg::Marker::ADD;
        delta_marker.scale.x = 0.02;
        delta_marker.color.r = 1.0f;
        delta_marker.color.g = 0.5f;
        delta_marker.color.b = 0.0f;
        delta_marker.color.a = 1.0f;
        delta_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
        delta_marker.points.push_back(current_armor->current_point);
        delta_marker.points.push_back(*latest_aim_point_);
        marker_array.markers.push_back(delta_marker);
      }
    }

    if (current_armor.has_value() && ballistic_sample.hit_time.has_value())
    {
      const auto hit_state = predictHitState(current_armor->unit.spinning_state, *ballistic_sample.hit_time);

      visualization_msgs::msg::Marker hit_center_marker = end_marker;
      hit_center_marker.ns = "ballistic_hit_unit_center";
      hit_center_marker.id = 7;
      hit_center_marker.pose.position = makePoint(hit_state.center_x, hit_state.center_y, hit_state.center_z);
      hit_center_marker.scale.x = 0.10;
      hit_center_marker.scale.y = 0.10;
      hit_center_marker.scale.z = 0.10;
      hit_center_marker.color.r = 0.4f;
      hit_center_marker.color.g = 0.8f;
      hit_center_marker.color.b = 1.0f;
      marker_array.markers.push_back(hit_center_marker);

      for (int armor_id = 0; armor_id < 4; ++armor_id)
      {
        const double r = armor_id % 2 == 0 ? hit_state.r1 : hit_state.r2;
        const double z = armor_id % 2 == 0 ? hit_state.z1 : hit_state.z2;
        const double theta = hit_state.theta + armor_id * M_PI / 2.0;

        visualization_msgs::msg::Marker hit_armor_marker;
        hit_armor_marker.header = tf->header;
        hit_armor_marker.ns = "ballistic_hit_unit_armor";
        hit_armor_marker.id = 8 + armor_id;
        hit_armor_marker.type = visualization_msgs::msg::Marker::CUBE;
        hit_armor_marker.action = visualization_msgs::msg::Marker::ADD;
        hit_armor_marker.pose.position = makePoint(
          hit_state.center_x - r * std::cos(theta),
          hit_state.center_y - r * std::sin(theta),
          z);
        tf2::Quaternion hit_q_tf;
        hit_q_tf.setRPY(0, armor_id % 2 == 0 ? 15. / 180. * M_PI : -15. / 180. * M_PI, theta);
        hit_q_tf.normalize();
        hit_armor_marker.pose.orientation = tf2::toMsg(hit_q_tf);
        hit_armor_marker.scale.x = 0.05;
        hit_armor_marker.scale.y = 0.135;
        hit_armor_marker.scale.z = 0.125;
        hit_armor_marker.color.r = armor_id == current_armor->armor_id ? 1.0f : 0.3f;
        hit_armor_marker.color.g = armor_id == current_armor->armor_id ? 0.4f : 0.9f;
        hit_armor_marker.color.b = 1.0f;
        hit_armor_marker.color.a = 1.0f;
        hit_armor_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
        marker_array.markers.push_back(hit_armor_marker);
      }
    }

    visualization_msgs::msg::Marker text_marker;
    text_marker.header = tf->header;
    text_marker.ns = "ballistic_text";
    text_marker.id = 3;
    text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_marker.action = visualization_msgs::msg::Marker::ADD;
    text_marker.pose.position = points.front();
    text_marker.pose.position.z += 0.25;
    text_marker.scale.z = 0.08;
    text_marker.color.r = 1.0f;
    text_marker.color.g = 1.0f;
    text_marker.color.b = 1.0f;
    text_marker.color.a = 1.0f;
    text_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
    std::ostringstream text_stream;
    text_stream << std::fixed << std::setprecision(1)
                << "mpc yaw: " << *latest_mpc_yaw_deg_
                << " pitch: " << *latest_mpc_pitch_deg_
                << " v: " << ballistic_bullet_speed_;
    if (latest_aim_point_.has_value())
    {
      text_stream << " hit";
    }
    if (current_armor.has_value() && latest_aim_point_.has_value())
    {
      text_stream << " lead:"
                  << std::sqrt(squaredDistance(current_armor->current_point, *latest_aim_point_));
    }
    if (ballistic_sample.hit_time.has_value())
    {
      text_stream << " t_hit:" << *ballistic_sample.hit_time;
    }
    text_marker.text = text_stream.str();
    marker_array.markers.push_back(text_marker);

    pub_ballistic_marker_array_->publish(marker_array);
    ballistic_markers_visible_ = true;
  }

  void publishGimbalMarkers()
  {
    const auto tf = lookupTransform(gimbal_parent_frame_, gimbal_child_frame_);
    if (!tf.has_value())
    {
      return;
    }

    visualization_msgs::msg::MarkerArray marker_array;
    const auto& translation = tf->transform.translation;
    const auto& rotation = tf->transform.rotation;

    tf2::Quaternion q_tf;
    tf2::fromMsg(rotation, q_tf);
    q_tf.normalize();

    const tf2::Matrix3x3 rotation_matrix(q_tf);
    constexpr double axis_length = 0.35;

    const auto make_axis_marker =
      [&](const int id,
          const float r,
          const float g,
          const float b,
          const tf2::Vector3& axis) {
        visualization_msgs::msg::Marker marker;
        marker.header = tf->header;
        marker.ns = "gimbal_attitude_axis";
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;

        geometry_msgs::msg::Point start;
        start.x = translation.x;
        start.y = translation.y;
        start.z = translation.z;

        const tf2::Vector3 direction = rotation_matrix * axis;
        geometry_msgs::msg::Point end;
        end.x = translation.x + axis_length * direction.x();
        end.y = translation.y + axis_length * direction.y();
        end.z = translation.z + axis_length * direction.z();

        marker.points.push_back(start);
        marker.points.push_back(end);
        marker.scale.x = 0.02;
        marker.scale.y = 0.04;
        marker.scale.z = 0.06;
        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.color.a = 1.0f;
        marker.lifetime = rclcpp::Duration::from_seconds(0.2);
        return marker;
      };

    marker_array.markers.push_back(make_axis_marker(0, 1.0f, 0.2f, 0.2f, tf2::Vector3(1.0, 0.0, 0.0)));
    marker_array.markers.push_back(make_axis_marker(1, 0.2f, 1.0f, 0.2f, tf2::Vector3(0.0, 1.0, 0.0)));
    marker_array.markers.push_back(make_axis_marker(2, 0.2f, 0.6f, 1.0f, tf2::Vector3(0.0, 0.0, 1.0)));

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    rotation_matrix.getRPY(roll, pitch, yaw);

    visualization_msgs::msg::Marker text_marker;
    text_marker.header = tf->header;
    text_marker.ns = "gimbal_attitude_text";
    text_marker.id = 3;
    text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_marker.action = visualization_msgs::msg::Marker::ADD;
    text_marker.pose.position.x = translation.x;
    text_marker.pose.position.y = translation.y;
    text_marker.pose.position.z = translation.z + 0.18;
    text_marker.scale.z = 0.08;
    text_marker.color.r = 1.0f;
    text_marker.color.g = 1.0f;
    text_marker.color.b = 1.0f;
    text_marker.color.a = 1.0f;
    text_marker.lifetime = rclcpp::Duration::from_seconds(0.2);

    std::ostringstream text_stream;
    text_stream << std::fixed << std::setprecision(1)
                << "yaw: " << rad2deg(yaw)
                << " pitch: " << rad2deg(pitch);
    text_marker.text = text_stream.str();
    marker_array.markers.push_back(text_marker);

    pub_gimbal_marker_array_->publish(marker_array);
  }
public:
  explicit Visual(const rclcpp::NodeOptions& options)
  : Node("SimModel", options)
  {
    RCLCPP_INFO(get_logger(), "Visual Node Started...");

    gimbal_parent_frame_ = declare_parameter<std::string>("gimbal_parent_frame", "odom_frame");
    gimbal_child_frame_ = declare_parameter<std::string>("gimbal_child_frame", "gimbal_frame");
    ballistic_parent_frame_ = declare_parameter<std::string>("ballistic_parent_frame", "odom_frame");
    ballistic_gimbal_frame_ = declare_parameter<std::string>("ballistic_gimbal_frame", "gimbal_frame");
    ballistic_bullet_speed_ = declare_parameter<double>("ballistic_bullet_speed", 22.4);
    ballistic_dt_ = declare_parameter<double>("ballistic_dt", 0.01);
    ballistic_max_time_ = declare_parameter<double>("ballistic_max_time", 10.0);
    ballistic_ground_z_ = declare_parameter<double>("ballistic_ground_z", -3.0);
    ballistic_max_points_ = declare_parameter<int>("ballistic_max_points", 300);
    ballistic_bullet_mass_ = declare_parameter<double>("ballistic_bullet_mass", 0.0032);
    ballistic_bullet_radius_ = declare_parameter<double>("ballistic_bullet_radius", 0.0085);
    ballistic_gravity_ = declare_parameter<double>("ballistic_gravity", 9.794);
    ballistic_rho_ = declare_parameter<double>("ballistic_rho", 1.169);
    ballistic_drag_mu_ = declare_parameter<double>("ballistic_drag_mu", 0.47);
    ballistic_hit_radius_ = declare_parameter<double>("ballistic_hit_radius", 0.08);
    ballistic_bullet_speed_ = std::max(ballistic_bullet_speed_, 1e-3);
    ballistic_dt_ = std::max(ballistic_dt_, 1e-4);
    ballistic_max_time_ = std::max(ballistic_max_time_, ballistic_dt_);
    ballistic_max_points_ = std::max(ballistic_max_points_, 2);
    ballistic_bullet_mass_ = std::max(ballistic_bullet_mass_, 1e-6);
    ballistic_bullet_radius_ = std::max(ballistic_bullet_radius_, 1e-6);
    ballistic_gravity_ = std::max(ballistic_gravity_, 0.0);
    ballistic_rho_ = std::max(ballistic_rho_, 0.0);
    ballistic_drag_mu_ = std::max(ballistic_drag_mu_, 0.0);
    ballistic_hit_radius_ = std::max(ballistic_hit_radius_, 1e-3);
    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
    
    pub_odom_marker_array_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/visualization/odom/marker_array",
      rclcpp::SensorDataQoS());

    pub_gimbal_marker_array_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/visualization/gimbal/marker_array",
      rclcpp::SensorDataQoS());

    pub_ballistic_marker_array_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/visualization/ballistic/marker_array",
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

    sub_mpc_yaw_ = create_subscription<std_msgs::msg::Float64>(
      "mpc_yaw",
      rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        latest_mpc_yaw_deg_ = msg->data;
        latest_mpc_yaw_stamp_ = now();
      });

    sub_mpc_pitch_ = create_subscription<std_msgs::msg::Float64>(
      "mpc_pitch",
      rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        latest_mpc_pitch_deg_ = msg->data;
        latest_mpc_pitch_stamp_ = now();
      });

    sub_fire_control_debug_ = create_subscription<autoaim_sys_interfaces::msg::FireControlDebug>(
      "debug/fire_control",
      rclcpp::SensorDataQoS(),
      [this](const autoaim_sys_interfaces::msg::FireControlDebug::SharedPtr msg) {
        geometry_msgs::msg::Point aim_point;
        aim_point.x = msg->aim_x;
        aim_point.y = msg->aim_y;
        aim_point.z = msg->aim_z;
        latest_aim_point_ = aim_point;
        latest_aim_shoot_id_ = static_cast<int>(std::lround(msg->aim_shoot_id));
        latest_allow_shoot_ = msg->allow_shoot != 0.0;
        latest_aim_point_stamp_ = now();
      });
    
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
        latest_spinning_units_ = *tracked_units;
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

    gimbal_visual_timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() {
        publishGimbalMarkers();
        publishBallisticMarkers();
      });
  }
};

} // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::Visual)
