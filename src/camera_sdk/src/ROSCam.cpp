#include "ROSCam.hpp"
// Camera's Type
const std::string TYPE_HK = "HK";
const std::string TYPE_MDVS = "MDVS";

// Parameters' Name
const std::string EXPOSURE_NAME = "exposure_time";
const std::string GAIN_NAME = "gain";
const std::string INFO_NAME = "camera_info_file";
const std::string ACSN_NAME = "camera_acsn";
const std::string NAMESPACE_NAME = "camera_namespace";
const std::string CAMERATYPE_NAME = "camera_type";

// about topic
const std::string IMAGE_TOPIC = "/capture";

namespace rmCamera
{
class RosCam : public rclcpp::Node
{
public:
  using setRes = rcl_interfaces::msg::SetParametersResult;
  explicit RosCam(const rclcpp::NodeOptions& options);
  ~RosCam();

private:
  std::unique_ptr<Camera> camera_;
  std::string camera_type_;

  std::string camera_acsn_;
  std::string camera_namespace_;
  int fail_count_ = 0;
  std::thread capture_thread_;
  sensor_msgs::msg::Image image_msg_;
  sensor_msgs::msg::CameraInfo camera_info_msg_;
  image_transport::CameraPublisher camera_pub_;

  std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;

  OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;

  void declareParams();
  void readCamInfo();
  setRes parametersCallback(const std::vector<rclcpp::Parameter>& parameters);
  void captureFunc();
  setRes setExpo(const double expo_us);
  setRes setGain(const double gain_db);
  void closeCam();
};


RosCam::RosCam(const rclcpp::NodeOptions& options) : Node("ros_camera_sdk", options)
{
  RCLCPP_INFO(this->get_logger(), "Openning Camera...");
  declareParams();
  camera_acsn_ = this->get_parameter(ACSN_NAME).as_string();
  camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_acsn_);
  camera_namespace_ = this->get_parameter(NAMESPACE_NAME).as_string();
  camera_type_ = this->get_parameter(CAMERATYPE_NAME).as_string();
  readCamInfo();

  camera_.reset(chooseCamera(camera_type_));
  auto camera_list_ = camera_->sdkList();
  RCLCPP_INFO(this->get_logger(), "%s Find %ld Camera.", camera_type_.c_str(), camera_list_.size());
  for(int i=0;i<camera_list_.size();i++)
    RCLCPP_INFO(this->get_logger(), "%s (%d,%s).", camera_type_.c_str(), i, camera_list_[i].c_str());

  auto res = camera_->open(camera_acsn_);
  if (!res.ok())
  {
    RCLCPP_ERROR(this->get_logger(), "Open Camera Failed(%s)", res.what().c_str());
    rclcpp::shutdown();
  }
  double nowExpo = this->get_parameter(EXPOSURE_NAME).as_double();
  double nowGain = this->get_parameter(GAIN_NAME).as_double();
  camera_->setExpo(nowExpo);
  camera_->setGain(nowGain);
  // if(camera_acsn_=="DA0498789")
  //   rclcpp::shutdown();

  bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", false);
  auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
  camera_pub_ = image_transport::create_camera_publisher(this, camera_namespace_ + IMAGE_TOPIC, qos);

  image_msg_.data.resize(camera_->camWidth * camera_->camHeight * 3);
  image_msg_.header.frame_id = "camera_optical_frame";
  image_msg_.encoding = "bgr8";

  params_callback_handle_ =
    this->add_on_set_parameters_callback(std::bind(&RosCam::parametersCallback, this, std::placeholders::_1));
  capture_thread_ = std::thread(&RosCam::captureFunc, this);
}

void RosCam::captureFunc()
{
  int failCount = 0;
  int imgCount = 0;
  time_t lastT = time(NULL);
  int frameCnt = 0;
  rclcpp::Time timeStamp;
  bool output = true;
  while (rclcpp::ok())
  {
    camera_info_msg_.header.stamp = image_msg_.header.stamp = this->now();
    auto res = camera_->grab(image_msg_.data.data(), timeStamp, this);
    // camera_info_msg_.header.stamp = image_msg_.header.stamp = timeStamp;
    if (res.ok())
    {
      //      long time_cost_ms = ((rclcpp::Time)image_msg_.header.stamp - before_grab).to_rmw_time().nsec / 1000000;
      //      RCLCPP_INFO(this->get_logger(), "Time cost: %ld", time_cost_ms);
      camera_info_msg_.height = image_msg_.height = camera_->camHeight;
      camera_info_msg_.width = image_msg_.width = camera_->camWidth;
      image_msg_.step = image_msg_.width * 3;
      
      camera_pub_.publish(image_msg_, camera_info_msg_);

      if(output)
      {
        imgCount++;
        frameCnt++;
        time_t nowt = time(NULL);
        if(nowt-lastT >= 4)
        {
          RCLCPP_INFO(this->get_logger(), "Collected %d, Current FPS %.1f", 
              imgCount, frameCnt/double(nowt-lastT));
          lastT = nowt;  
          frameCnt = 0;  
        }
      }
      failCount = 0;
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Failed to get image buffer, for(%s)", res.what().c_str());
      failCount++;
    }
    if (failCount > 10)
    {
      RCLCPP_FATAL(this->get_logger(), "Failed to get image buffer, exit!");
      rclcpp::shutdown();
    }
  }
}
RosCam::setRes RosCam::setExpo(const double expo_us)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  auto res = camera_->setExpo(expo_us);
  if (!res.ok())
  {
    result.successful = false;
    result.reason = "Failed to set exposure time, for(" + res.what() + ")";
  }
  return result;
}
RosCam::setRes RosCam::setGain(const double gain_db)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  auto res = camera_->setGain(gain_db);
  if (!res.ok())
  {
    result.successful = false;
    result.reason = "Failed to set gain, for(" + res.what() + ")";
  }
  return result;
}
void RosCam::closeCam()
{
  auto res = camera_->close();
  if (!res.ok())
    RCLCPP_ERROR(this->get_logger(), "Close Camera Error, for(%s)", res.what().c_str());
}
RosCam::~RosCam()
{
  if (capture_thread_.joinable())
    capture_thread_.join();

  closeCam();
  RCLCPP_INFO(this->get_logger(), "Camera %s destoried.", camera_acsn_.c_str());
}
void RosCam::declareParams()
{
  rcl_interfaces::msg::ParameterDescriptor param_desc;
  param_desc.integer_range.resize(1);
  param_desc.integer_range[0].step = 1;

  // Exposure time
  param_desc.description = "Exposure time in microseconds";
  param_desc.integer_range[0].from_value = 0;
  param_desc.integer_range[0].to_value = 40000;
  double exposure_time = this->declare_parameter<double>(EXPOSURE_NAME, 2000.0);
  RCLCPP_INFO(this->get_logger(), "Exposure time: %f", exposure_time);

  // Gain
  param_desc.description = "Gain";
  param_desc.integer_range[0].from_value = 0;
  param_desc.integer_range[0].to_value = 1000;
  double gain = this->declare_parameter<double>(GAIN_NAME, 8.0);
  RCLCPP_INFO(this->get_logger(), "Gain: %f", gain);

  // CameraAcSn
  std::string acsn = this->declare_parameter(ACSN_NAME, "null");
  RCLCPP_INFO(this->get_logger(), "Camera AcSn: %s", acsn.c_str());

  // CameraInfo
  std::string info = this->declare_parameter(INFO_NAME, "null");
  RCLCPP_INFO(this->get_logger(), "Camera Info: %s", info.c_str());

  // CameraTopic
  std::string topic = this->declare_parameter(NAMESPACE_NAME, "null");
  RCLCPP_INFO(this->get_logger(), "Camera Topic: %s", topic.c_str());

  // CameraType
  std::string type = this->declare_parameter(CAMERATYPE_NAME, "null");
  RCLCPP_INFO(this->get_logger(), "Camera Type: %s", type.c_str());
}
void RosCam::readCamInfo()
{
  auto info_url_ = this->get_parameter(INFO_NAME).as_string();
  if (camera_info_manager_->validateURL(info_url_))
  {
    camera_info_manager_->loadCameraInfo(info_url_);
    camera_info_msg_ = camera_info_manager_->getCameraInfo();
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", info_url_.c_str());
  }
}
RosCam::setRes RosCam::parametersCallback(const std::vector<rclcpp::Parameter>& parameters)
{
  std::string paramName;
  for (const auto& param : parameters)
  {
    paramName = param.get_name();
    if (paramName == EXPOSURE_NAME)
      return setExpo(param.as_double());
    if (paramName == GAIN_NAME)
      return setGain(param.as_double());
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  result.reason = "Unknown parameter: " + paramName;
  return result;
}

Camera* chooseCamera(const std::string& cameraType)
{
  if (cameraType == TYPE_HK)
  {
    return new HKCam();
  }
  return nullptr;
}
}  // namespace rmCamera

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rmCamera::RosCam)