#include <rclcpp/rclcpp.hpp>
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"
#include "autoaim_sys_interfaces/msg/armor.hpp"
#include "autoaim_sys_interfaces/msg/unit.hpp"
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <ranges>

#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

namespace rm
{
namespace tools
{
class Model2Measure : public rclcpp::Node
{
private:
  rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr sub_odom_tracked_units_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::Units>::SharedPtr pub_odom_units_;
public:
  explicit Model2Measure(const rclcpp::NodeOptions& options)
  : Node("Model2Measure", options)
  {
    RCLCPP_INFO(get_logger(), "Model2Measure Node Started...");

    pub_odom_units_ = create_publisher<autoaim_sys_interfaces::msg::Units>(
      "/model2measure/autoaim/units",
      10
    );

    sub_odom_tracked_units_ = create_subscription<autoaim_sys_interfaces::msg::TrackedSpinningUnits>(
      "/tracker/normal_spinning_model/odom_tracked_units",
      10,
      [this](const autoaim_sys_interfaces::msg::TrackedSpinningUnits::ConstSharedPtr odom_tracked_units) {
        autoaim_sys_interfaces::msg::Units odom_units{};

        odom_units.header = odom_tracked_units->header;

        const auto& odom_tracked_units_size = odom_tracked_units->tracked_units.size();
        const auto& odom_units_size = odom_units.units.size();
        
        if (UNLIKELY(odom_tracked_units_size != odom_units_size)) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "odom_tracked_units_size != odom_units_size, skip!!!");
          return;
        }

        const auto units_size = std::min(odom_tracked_units_size, odom_units_size);
        for (size_t unit_id = 0; unit_id < units_size; ++unit_id) {
          const auto& otu = odom_tracked_units->tracked_units.at(unit_id);
          const auto& ss = otu.spinning_state;
          
          if (!otu.is_tracked) continue;
          
          auto& ou = odom_units.units.at(unit_id);

          // Get Armors
          size_t armors_size = (otu.unit_type == "Outpost") ? 3 : 4;

          for (size_t armor_id = 0; armor_id < armors_size; ++armor_id) {
            autoaim_sys_interfaces::msg::Armor armor{};

            const int pair_id = armor_id % 2;
            auto r = (pair_id == 0) ? ss.r1 : ss.r2;
            auto z = (pair_id == 0) ? ss.center_z : ss.center_z + ss.pz;
            auto theta = std_rad(ss.theta + deg2rad(90) * armor_id);

            armor.pose.position.x = ss.center_x - r * std::cos(theta);
            armor.pose.position.y = ss.center_y - r * std::sin(theta);
            armor.pose.position.z = z;

            tf2::Quaternion q;
            q.setRPY(0, deg2rad(-15), theta);

            armor.pose.orientation.w = q.w();
            armor.pose.orientation.x = q.x();
            armor.pose.orientation.y = q.y();
            armor.pose.orientation.z = q.z();

            ou.armors.emplace_back(armor);
          }

          std::ranges::sort(ou.armors, [](const auto& armor1, const auto& armor2){
            const auto dist1 = armor1.pose.position.x*armor1.pose.position.x +
                               armor1.pose.position.y*armor1.pose.position.y +
                               armor1.pose.position.z*armor1.pose.position.z;
            const auto dist2 = armor2.pose.position.x*armor2.pose.position.x +
                               armor2.pose.position.y*armor2.pose.position.y +
                               armor2.pose.position.z*armor2.pose.position.z;

            return dist1 < dist2;
          });
          
        }
        pub_odom_units_->publish(odom_units);
      }
    );
  }

  // 转换为[-PI,PI] 　单位:弧度制
  static inline double std_rad(double angle)
  {
    const double result = fmod(angle + M_PI, 2.0 * M_PI);
    if (result <= 0.0) return result + M_PI;
    return result - M_PI;
  }
  static constexpr double rad2deg(double rad) noexcept
  {
    constexpr double RAD_TO_DEG = 180.0 / M_PI;
    return rad * RAD_TO_DEG;
  }
  static constexpr double deg2rad(double deg) noexcept
  {
    constexpr double DEG_TO_RAD = M_PI / 180.0;
    return deg * DEG_TO_RAD;
  }
};
}
} // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::tools::Model2Measure)