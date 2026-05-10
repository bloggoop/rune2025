#include <rclcpp/rclcpp.hpp>
#include "autoaim_sys_interfaces/msg/units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_armor.hpp"
#include "autoaim_sys_interfaces/msg/tracked_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_units.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_unit.hpp"
#include "autoaim_sys_interfaces/msg/tracked_spinning_units.hpp"

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// TF2
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <unordered_map>

#include "ranges"

namespace rm
{
namespace sim
{
class SimModel : public rclcpp::Node
{
  class AsyncParametersClientModify : public rclcpp::AsyncParametersClient
  {
    using ResultFutureSharedPtr = std::shared_future<rcl_interfaces::msg::SetParametersResult>;
  private:
    ResultFutureSharedPtr result_future_;
    std::vector<rclcpp::Parameter> params_;
    std::vector<rclcpp::Parameter> last_modify_;
    rclcpp::Node* node_;
    std::string node_name_;
  public:
    RCLCPP_SMART_PTR_DEFINITIONS(AsyncParametersClientModify)

    AsyncParametersClientModify(rclcpp::Node* node, const std::string& node_name)
      : rclcpp::AsyncParametersClient(node, node_name), node_(node), node_name_(node_name) {}

    void set_parameters(const std::vector<rclcpp::Parameter>& params)
    {
      using namespace std::chrono_literals;
      if (!this->service_is_ready())
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,"%s service not available, skipping parameter set.", node_name_.c_str());
        return;
      }

      auto modify_view = params
      | std::ranges::views::filter(
        [this](const rclcpp::Parameter& param)
        {
          auto last_param = std::find_if(this->params_.begin(), this->params_.end(),
            [param](const rclcpp::Parameter& p)
            {
              return p.get_name() == param.get_name();
            });
          
          if (last_param == this->params_.end())
          {
            return true;
          }
          
          if (*last_param != param)
          {
            return true;
          }

          return false;
        });

      if (modify_view.empty()) return;

      const std::vector<rclcpp::Parameter> modify(modify_view.begin(), modify_view.end());

      const auto result_callback =
      [this, modify](const ResultFutureSharedPtr& future_result)
      {
        const auto result = future_result.get();
        if (!result.successful)
        {
          RCLCPP_ERROR(node_->get_logger(), "Failed to set parameter: %s", result.reason.c_str());
          return;
        }
        
        std::stringstream ss;
        ss << "\nSuccessfully set parameters:";
        ss << "\n    Node name: " << node_name_.c_str();
        for (const auto& param : modify)
        {
          ss << "\n        Parameter name: " << param.get_name();
          ss << "\n            Parameter value (" << param.get_type_name() << "): " << param.value_to_string();
        }
        RCLCPP_INFO(node_->get_logger(), "%s", ss.str().c_str());
      };

      if (!result_future_.valid())
      {
        result_future_ = this->set_parameters_atomically(modify, result_callback);
        last_modify_ = modify;
        return;
      }

      if (result_future_.wait_for(0s) == std::future_status::ready)
      {
        if (result_future_.get().successful)
        {
          for (const auto& param : last_modify_)
          {
            auto match_param = std::find_if(this->params_.begin(), this->params_.end(),
              [param](rclcpp::Parameter& p)
              {
                return p.get_name() == param.get_name();
              });
            if (match_param == this->params_.end())
            {
              this->params_.emplace_back(param);
              continue;
            }
            *match_param = param;
          }
        }

        if (modify != last_modify_)
        {
          result_future_ = this->set_parameters_atomically(modify, result_callback);
          last_modify_ = modify;
        }
      }

    }
  };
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
  struct PointToPointMotionParams
  {
    bool enable;
    double start_x;
    double start_y;
    double target_x;
    double target_y;
    double frequency;
  };
  struct PointToPointMotionState
  {
    bool initialized = false;
    bool forward_to_target = true;
    double segment_time = 0.0;
    double segment_duration = 0.0;
    double line_length = 0.0;
    double dir_x = 1.0;
    double dir_y = 0.0;
    PointToPointMotionParams params{};
  };
  struct SinusoidalDthetaParams
  {
    bool enable;
    double offset;
    double amplitude;
    double frequency;
    double phase;
  };
  SpinModel sm_;
  PointToPointMotionParams motion_params_{};
  PointToPointMotionState motion_state_{};
  SinusoidalDthetaParams sinusoidal_dtheta_params_{};
  double sinusoidal_dtheta_time_ = 0.0;
  double time_scale_ = 1.0;
  rclcpp::Time last_stamp_;
  rclcpp::Publisher<autoaim_sys_interfaces::msg::TrackedSpinningUnits>::SharedPtr pub_odom_tracked_units_;

  // TF2
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster_;

  std::unordered_map<uint8_t, std::string> autoaim_mode_map_ = {
    {0x00,  "normal"},
    {0x01, "autoaim"},
    {0x02,   "small"},
    {0x03,     "big"}
  };
  AsyncParametersClientModify::SharedPtr fc_param_client_modify_;
public:
  explicit SimModel(const rclcpp::NodeOptions& options)
  : Node("SimModel", options)
  {
    RCLCPP_INFO(get_logger(), "SimModel Node Started...");

    declareParams();
    checkParams();
    loadParams();

    fc_param_client_modify_ =
      std::make_shared<AsyncParametersClientModify>(this, "fire_control_package");
    if (motion_params_.enable)
    {
      resetPointToPointMotion();
    }

    last_stamp_ = this->now();

    // TF2
    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf2_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    pub_odom_tracked_units_ = this->create_publisher<autoaim_sys_interfaces::msg::TrackedSpinningUnits>(
      "/tracker/normal_spinning_model/odom_tracked_units",
      10);
    using namespace std::chrono_literals;
    pub_model_timer_ = this->create_wall_timer(10ms, std::bind(&SimModel::pubModel, this));

  }

  void pubModel()
  {
    paramsUpdater();
    autoaim_sys_interfaces::msg::TrackedSpinningUnits tsu;
    tsu.header.frame_id = "odom_frame";
    tsu.header.stamp = this->now();

    tsu.tracked_units[2].header.stamp = this->now();
    tsu.tracked_units[2].header.frame_id = tsu.header.frame_id;
    tsu.tracked_units[2].is_tracked = true;
    tsu.tracked_units[2].armor_size = "Small";
    tsu.tracked_units[2].unit_type = "ODWInfantry";

    autoaim_sys_interfaces::msg::SpinningState ss;

    const auto now_stamp = this->now();
    const auto raw_dt = (now_stamp - last_stamp_).to_chrono<Second>();
    last_stamp_ = now_stamp;
    const auto dt = Second{raw_dt.count() * std::max(0.0, time_scale_)};

    if (motion_params_.enable)
    {
      updatePointToPointMotion(dt);
    }
    else if (sinusoidal_dtheta_params_.enable)
    {
      updateSinusoidalAngularMotion(dt);
    }
    else
    {
      sm_.update(dt);
    }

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

    geometry_msgs::msg::TransformStamped ts;
    ts.header.stamp = now_stamp;
    ts.header.frame_id = "odom_frame";
    ts.child_frame_id = "gimbal_frame";
    tf2::Quaternion q(0, 0, 0, 1);
    q.normalize();
    ts.transform.rotation = tf2::toMsg(q);
    tf2_broadcaster_->sendTransform(ts);

    modifyAutoAimMode(0x01);
  }

  void modifyAutoAimMode(uint8_t autoaim_mode)
  {
    std::string autoaim_mode_str = autoaim_mode_map_.at(autoaim_mode);
    // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %s", autoaim_mode.c_str());
    fc_param_client_modify_->set_parameters({rclcpp::Parameter("autoaim_mode", autoaim_mode_str)});
  }

  void declareParams()
  {
    try
    {
      using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
      using P = rclcpp::ParameterValue;

      const ParamsMap params{
        {"center_x",       P(3.0)},
        {"center_dx",      P(0.0)},
        {"center_y",       P(0.0)},
        {"center_dy",      P(0.0)},
        {"dtheta",         P(-4.0)},
        {"sinusoidal_dtheta_mode_enable", P(false)},
        {"sinusoidal_dtheta_offset", P(0.0)},
        {"sinusoidal_dtheta_amplitude", P(4.0)},
        {"sinusoidal_dtheta_frequency", P(0.5)},
        {"sinusoidal_dtheta_phase", P(0.0)},
        {"r1",             P(0.4)},
        {"r2",             P(0.4)},
        {"z1",             P(-0.4)},
        {"z2",             P(-0.4 + 0.1)},
        {"point_to_point_mode_enable", P(false)},
        {"move_start_x", P(3.0)},
        {"move_start_y", P(2.0)},
        {"move_target_x", P(1.0)},
        {"move_target_y", P(-1.0)},
        {"move_speed_frequency", P(0.5)},
        {"time_scale", P(1.0)},
      };
      this->declare_parameters("", params);
    }
    catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & e)
    {
      RCLCPP_ERROR(this->get_logger(), "Declare Params error: %s", e.what());
      exit(101);
    }
  }

  void loadParams()
  {
    motion_params_.enable = get_parameter("point_to_point_mode_enable").as_bool();
    motion_params_.start_x = get_parameter("move_start_x").as_double();
    motion_params_.start_y = get_parameter("move_start_y").as_double();
    motion_params_.target_x = get_parameter("move_target_x").as_double();
    motion_params_.target_y = get_parameter("move_target_y").as_double();
    motion_params_.frequency = get_parameter("move_speed_frequency").as_double();
    time_scale_ = get_parameter("time_scale").as_double();
    sinusoidal_dtheta_params_.enable = get_parameter("sinusoidal_dtheta_mode_enable").as_bool();
    sinusoidal_dtheta_params_.offset = get_parameter("sinusoidal_dtheta_offset").as_double();
    sinusoidal_dtheta_params_.amplitude = get_parameter("sinusoidal_dtheta_amplitude").as_double();
    sinusoidal_dtheta_params_.frequency = get_parameter("sinusoidal_dtheta_frequency").as_double();
    sinusoidal_dtheta_params_.phase = get_parameter("sinusoidal_dtheta_phase").as_double();

    if (!motion_params_.enable)
    {
      sm_.center_x  = get_parameter("center_x").as_double();
      sm_.center_dx = get_parameter("center_dx").as_double();
      sm_.center_y  = get_parameter("center_y").as_double();
      sm_.center_dy = get_parameter("center_dy").as_double();
    }
    sm_.dtheta    = get_parameter("dtheta").as_double();
    sm_.r1        = get_parameter("r1").as_double();
    sm_.r2        = get_parameter("r2").as_double();
    sm_.z1        = get_parameter("z1").as_double();
    sm_.z2        = get_parameter("z2").as_double();

    if (motion_params_.enable && sinusoidal_dtheta_params_.enable)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Both point_to_point_mode_enable and sinusoidal_dtheta_mode_enable are true. Sinusoidal dtheta is disabled while translation mode is active.");
    }
    else if (sinusoidal_dtheta_params_.enable &&
      (std::abs(sm_.center_dx) > 1e-9 || std::abs(sm_.center_dy) > 1e-9))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "sinusoidal_dtheta_mode_enable is true. center_dx/center_dy translation is ignored.");
    }
  }

  void checkParams()
  {
    try
    {
      const auto params_name = list_parameters({}, 1).names;
      if (params_name.empty())
      {
        RCLCPP_ERROR(get_logger(), "No Parameters Loaded.");
        exit(101);
      }

      const auto show_params = get_parameters(params_name);

      for (const auto& param : show_params)
      {
        RCLCPP_INFO(get_logger(), "%s = %s", param.get_name().c_str(), param.value_to_string().c_str());
      }
    }
    catch(const rclcpp::exceptions::ParameterNotDeclaredException& e)
    {
      RCLCPP_ERROR(get_logger(), "Load Params error: %s", e.what());
      exit(101);
    }
  }

  void paramsUpdater()
  {
    loadParams();
    refreshPointToPointMotionConfig();
  }

  void refreshPointToPointMotionConfig()
  {
    if (!motion_params_.enable)
    {
      motion_state_.initialized = false;
      return;
    }

    if (!motion_state_.initialized || isPointToPointConfigChanged())
    {
      resetPointToPointMotion();
    }
  }

  bool isPointToPointConfigChanged() const
  {
    return motion_state_.params.enable != motion_params_.enable
      || motion_state_.params.start_x != motion_params_.start_x
      || motion_state_.params.start_y != motion_params_.start_y
      || motion_state_.params.target_x != motion_params_.target_x
      || motion_state_.params.target_y != motion_params_.target_y
      || motion_state_.params.frequency != motion_params_.frequency;
  }

  void resetPointToPointMotion()
  {
    motion_state_.initialized = true;
    motion_state_.forward_to_target = true;
    motion_state_.segment_time = 0.0;
    motion_state_.params = motion_params_;

    const double dx = motion_params_.target_x - motion_params_.start_x;
    const double dy = motion_params_.target_y - motion_params_.start_y;
    motion_state_.line_length = std::hypot(dx, dy);

    if (motion_state_.line_length <= 1e-9 || motion_params_.frequency <= 0.0)
    {
      motion_state_.segment_duration = 0.0;
      motion_state_.dir_x = 1.0;
      motion_state_.dir_y = 0.0;
      sm_.center_x = motion_params_.start_x;
      sm_.center_y = motion_params_.start_y;
      sm_.center_dx = 0.0;
      sm_.center_dy = 0.0;
      return;
    }

    motion_state_.segment_duration = 1.0 / motion_params_.frequency;
    motion_state_.dir_x = dx / motion_state_.line_length;
    motion_state_.dir_y = dy / motion_state_.line_length;
    sm_.center_x = motion_params_.start_x;
    sm_.center_y = motion_params_.start_y;
    sm_.center_dx = 0.0;
    sm_.center_dy = 0.0;
  }

  void updatePointToPointMotion(Second dt)
  {
    if (!motion_state_.initialized)
    {
      resetPointToPointMotion();
    }

    if (motion_state_.segment_duration <= 0.0 || motion_state_.line_length <= 1e-9)
    {
      sm_.center_x = motion_params_.start_x;
      sm_.center_y = motion_params_.start_y;
      sm_.center_dx = 0.0;
      sm_.center_dy = 0.0;
      return;
    }

    motion_state_.segment_time += std::max(0.0, dt.count());
    while (motion_state_.segment_time > motion_state_.segment_duration)
    {
      motion_state_.segment_time -= motion_state_.segment_duration;
      motion_state_.forward_to_target = !motion_state_.forward_to_target;
    }

    const double duration = motion_state_.segment_duration;
    const double t = std::min(motion_state_.segment_time, duration);
    const double line_length = motion_state_.line_length;
    const double amplitude = (line_length * M_PI) / (2.0 * duration);
    const double phase = M_PI * t / duration;
    const double s = 0.5 * line_length * (1.0 - std::cos(phase));
    const double speed = amplitude * std::sin(phase);
    const double base_x = motion_state_.forward_to_target ? motion_params_.start_x : motion_params_.target_x;
    const double base_y = motion_state_.forward_to_target ? motion_params_.start_y : motion_params_.target_y;
    const double direction = motion_state_.forward_to_target ? 1.0 : -1.0;

    sm_.center_x = base_x + direction * motion_state_.dir_x * s;
    sm_.center_y = base_y + direction * motion_state_.dir_y * s;
    sm_.center_dx = direction * motion_state_.dir_x * speed;
    sm_.center_dy = direction * motion_state_.dir_y * speed;
  }

  void updateSinusoidalAngularMotion(Second dt)
  {
    if (motion_params_.enable)
    {
      return;
    }

    sinusoidal_dtheta_time_ += std::max(0.0, dt.count());
    const double omega = 2.0 * M_PI * sinusoidal_dtheta_params_.frequency;
    sm_.dtheta = sinusoidal_dtheta_params_.offset +
      sinusoidal_dtheta_params_.amplitude *
      std::sin(omega * sinusoidal_dtheta_time_ + sinusoidal_dtheta_params_.phase);
    sm_.theta += sm_.dtheta * dt.count();
    sm_.theta = std_rad(sm_.theta);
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
