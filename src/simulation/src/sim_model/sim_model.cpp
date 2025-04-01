#include <rclcpp/rclcpp.hpp>
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"

namespace rm
{
namespace sim
{
class SimModel : public rclcpp::Node
{
private:
  using Second = std::chrono::duration<double>;
  rclcpp::TimerBase::SharedPtr pub_model_timer_;
  struct SpinModel
  {
    double center_x;
    double center_dx;
    double center_y;
    double center_dy;
    double theta;
    double dtheta;
    double r1;
    double r2;
    double z1;
    double z2;
    SpinModel update(Second dt)
    {
      center_x += center_dx * dt.count();
      center_y += center_dy * dt.count();
      theta    += dtheta    * dt.count();
      theta    =  std_rad(theta);

      return *this;
    }
  };
  SpinModel sm_;
  rclcpp::Time last_stamp_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr pub_odom_tracked_units_;
public:
  explicit SimModel(const rclcpp::NodeOptions& options)
  : Node("SimModel", options)
  {
    RCLCPP_INFO(get_logger(), "SimModel Node Started...");

    sm_.center_x  = 5;
    sm_.center_dx = 0;
    sm_.center_y  = 0;
    sm_.center_dy = 0;
    sm_.theta     = 0;
    sm_.dtheta    = 8;
    sm_.r1        = 0.2;
    sm_.r2        = 0.4;
    sm_.z1        = 0.1;
    sm_.z2        = -0.1;

    last_stamp_ = this->now();

    pub_odom_tracked_units_ = this->create_publisher<autoaim_sys_interfaces::msg::TrackedSpinningUnits>(
      "/tracker/normal_spinning_model/odom_tracked_units",
      10);
    using namespace std::chrono_literals;
    pub_model_timer_ = this->create_wall_timer(10ms, std::bind(&SimModel::pubModel, this));

  }

  void pubModel()
  {
    autoaim_sys_interfaces::msg::TrackedSpinningUnits tsu;
    tsu.header.stamp = this->now();

    tsu.tracked_units[2].header.stamp = this->now();
    tsu.tracked_units[2].is_tracked = true;
    tsu.tracked_units[2].armor_size = "Small";
    tsu.tracked_units[2].unit_type = "ODWInfantry";

    autoaim_sys_interfaces::msg::SpinningState ss;

    const auto now_stamp = this->now();
    const auto dt = (now_stamp - last_stamp_).to_chrono<Second>();
    last_stamp_ = now_stamp;
    sm_.update(dt);

    ss.center_x  = sm_.center_x;
    ss.center_dx = sm_.center_dx;
    ss.center_y  = sm_.center_y;
    ss.center_dy = sm_.center_dy;
    ss.theta     = sm_.theta;
    ss.dtheta    = sm_.dtheta;
    ss.r1        = sm_.r1;
    ss.r2        = sm_.r2;
    ss.z1        = sm_.z1;
    ss.z2        = sm_.z2;

    tsu.tracked_units[2].spinning_state = ss;

    pub_odom_tracked_units_->publish(tsu);
  }

  // 转换为[-PI,PI] 　单位:弧度制
  static inline double std_rad(double angle)
  {
    const double result = fmod(angle + M_PI, 2.0 * M_PI);
    if (result <= 0.0) return result + M_PI;
    return result - M_PI;
  }
};
}
} // namespace rm

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::sim::SimModel)