#include "ba_solver/ba_solver_node.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <opencv2/opencv.hpp>
namespace rm::basolver
{
BaSolver::BaSolver(const rclcpp::NodeOptions& options)
: Node("basolver", options)
{
  RCLCPP_INFO(get_logger(), "BaSolver Node Started...");
  
  declareParams();
  loadParams();

  // Build ROS2 Components
  const std::string sub_camera_units_topic = get_parameter("sub_camera_units_topic_name").as_string();
  const std::string pub_odom_units_topic   = get_parameter("pub_odom_units_topic_name").as_string();
  source_frame_                            = get_parameter("source_frame").as_string();
  target_frame_                            = get_parameter("target_frame").as_string();
  
  pub_odom_units_ =
  this->create_publisher<autoaim_sys_interfaces::msg::Units>(
    pub_odom_units_topic,
    10);
  pnp_solver_ = std::make_unique<PnPSolver>();
  // TF2
  // message_filter
  std::chrono::duration<int> buffer_timeout(10);
  tf2_buffer_ =
      std::make_shared<tf2_ros::Buffer>(this->get_clock());
  const auto timer_interface =
      std::make_shared<tf2_ros::CreateTimerROS>(
          this->get_node_base_interface(),
          this->get_node_timers_interface());
  tf2_buffer_->setCreateTimerInterface(timer_interface);
  tf2_listener_ =
    std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  // Subscribe
  units_sub_.subscribe(this, sub_camera_units_topic);
  tf2_filter_ =
      std::make_shared<tf2_ros::MessageFilter<autoaim_sys_interfaces::msg::Units>>(
          units_sub_,
          *tf2_buffer_,
          target_frame_,
          100,
          this->get_node_logging_interface(),
          this->get_node_clock_interface(),
          buffer_timeout);
  // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
  sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    sub_camera_info_topic_name_,
    rclcpp::SensorDataQoS(),
    std::bind(&BaSolver::cameraInfoCallback, this, std::placeholders::_1));
  tf2_filter_->registerCallback(&BaSolver::unitsCallback, this);
  // 直接订阅消息

  R_camera_gimbal << 1, 0, 0, 0, 1, 0, 0, 0, 1;
}

void BaSolver::unitsCallback(const autoaim_sys_interfaces::msg::Units::ConstSharedPtr& camera_units)
{
  if (camera_units->units.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Units is empty.");
    return;
  }
    // Camera Frame to Odom Frame Transform
  {
    geometry_msgs::msg::TransformStamped camera2odom_transform;
    try
    {
      camera2odom_transform =
        tf2_buffer_->lookupTransform(
          target_frame_,
          source_frame_,
          camera_units->header.stamp);
      auto msg_q = camera2odom_transform.transform.rotation;
      tf2::Quaternion tf_q;
      tf2::fromMsg(msg_q, tf_q);
      tf2::Matrix3x3 tf2_matrix = tf2::Matrix3x3(tf_q);
      camera_to_imu_ << tf2_matrix.getRow(0)[0], tf2_matrix.getRow(0)[1],
        tf2_matrix.getRow(0)[2], tf2_matrix.getRow(1)[0],
        tf2_matrix.getRow(1)[1], tf2_matrix.getRow(1)[2],
        tf2_matrix.getRow(2)[0], tf2_matrix.getRow(2)[1],
        tf2_matrix.getRow(2)[2]; 
    }
    catch (const tf2::TransformException &ex)
    {
      RCLCPP_WARN(this->get_logger(), "TF2 Transform Failure: %s.", ex.what());
    }
    catch (...)
    {
      RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
    }
  }
  
    // Camera Units to Odom Units
  {
    autoaim_sys_interfaces::msg::Units odom_units;
    odom_units.header.frame_id = target_frame_;
    odom_units.header.stamp = camera_units->header.stamp;

    for (int i = 0; i < 8; ++i)
    {
      const auto& camera_unit = camera_units->units.at(i);

      if (camera_unit.armors.empty()) continue;

      auto& odom_unit = odom_units.units.at(i);
      odom_unit.unit_type = camera_unit.unit_type;

      // convert camera frame to odom frame
      for (const auto& camera_armor : camera_unit.armors)
      {
      // Protect
      if (
      !std::isnormal(camera_armor.pose.position.x) ||
      !std::isnormal(camera_armor.pose.position.y) ||
      !std::isnormal(camera_armor.pose.position.z) ||
      !std::isnormal(camera_armor.pose.orientation.w) ||
      !std::isnormal(camera_armor.pose.orientation.x) ||
      !std::isnormal(camera_armor.pose.orientation.y) ||
      !std::isnormal(camera_armor.pose.orientation.z))
      {
        RCLCPP_WARN(this->get_logger(), "%s 's %s is not normal.", camera_unit.unit_type.c_str(), camera_armor.label.c_str());
        return;
      }
      const auto& q_msg = camera_armor.pose.orientation;
      tf2::Quaternion tf_qa(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
      double roll3, pitch3, yaw3;
      tf2::Matrix3x3(tf_qa).getRPY(roll3, pitch3, yaw3);
  
      autoaim_sys_interfaces::msg::Armor odom_armor;
      odom_armor.r_angle = static_cast<float>(yaw3* 180 /M_PI);
      std::vector<cv::Mat> rvecs, tvecs,r_vec_ros, t_vec_ros;

      const cv::Mat REP103_2_OpenCV = (cv::Mat_<double>(3, 3) << 
      0, -1,  0,
      0,  0, -1,
      1,  0,  0);

      for (const auto& camera_pose : camera_armor.ippe_poses)
      {  
        const auto& q = camera_pose.orientation;
        Eigen::Quaterniond eigen_quat(q.w, q.x, q.y, q.z);
        Eigen::Matrix3d rot_mat = eigen_quat.toRotationMatrix();

        cv::Mat cv_rot(3, 3, CV_64F);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                cv_rot.at<double>(r, c) = rot_mat(r, c);

        cv::Mat rvec;
        cv::Rodrigues(cv_rot, rvec);

        const auto& p = camera_pose.position;
        cv::Mat tvec = (cv::Mat_<double>(3, 1) << p.x* 1.0e3, p.y* 1.0e3, p.z* 1.0e3);
        cv::Mat tvec_ros = (cv::Mat_<double>(3, 1) << p.x, p.y, p.z);
        rvecs.push_back(REP103_2_OpenCV * rvec); //opencv坐标系
        tvecs.push_back(REP103_2_OpenCV * tvec);

        r_vec_ros.push_back(rvec); //ros坐标系
        t_vec_ros.push_back(REP103_2_OpenCV * tvec);

      } 
      // sortPnPResult(camera_armor,rvecs, tvecs); 
      cv::Mat rmat,rmat_ros;
      cv::Rodrigues(rvecs[0], rmat);
      cv::Rodrigues(r_vec_ros[0], rmat_ros);

      Eigen::Matrix3d R = utils::cvToEigen(rmat);
      Eigen::Matrix3d R_ros = utils::cvToEigen(rmat_ros);
      Eigen::Vector3d t = utils::cvToEigen(tvecs[0]); 
      Eigen::Vector3d t_ros = utils::cvToEigen(t_vec_ros[0]); 

      double armor_roll =
        rotationMatrixToRPY(R_camera_gimbal * R)[0] * 180 / M_PI;
      //存储3D点和2D点  
      std::vector<cv::Point3f> obj_pts;
      for (const auto& pt : camera_armor.object_points) 
      {
        obj_pts.emplace_back(pt.x, pt.y, pt.z);
      }
      std::vector<cv::Point2f> img_pts;
      for (size_t i = 0; i + 1 < camera_armor.armor_angle_points.size(); i += 2) 
      {
      img_pts.emplace_back(camera_armor.armor_angle_points[i],camera_armor.armor_angle_points[i + 1]);
      }

      Eigen::Matrix3d K;
      for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j)
              K(i, j) = camera_info_.camera_matrix.at<double>(i, j);
      
      Eigen::Matrix3d  R_imu_opencv = camera_to_imu_ * R;
      Eigen::Matrix3d  R_imu_ros = camera_to_imu_ * R_ros;

      Eigen::Matrix3d R_again = pnp_solver_-> solveBa(camera_armor,t,R_ros,camera_to_imu_,obj_pts,img_pts,K) ;
      Eigen::Quaterniond q(R_again);
      tf2::Quaternion tf_q(q.x(), q.y(), q.z(), q.w());
      double roll, pitch, yaw;
      tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
      odom_armor.l_angle = static_cast<float>(yaw* 180 /M_PI);
      cv::Mat R_again_cv(3, 3, CV_64F);
      R_again_cv = utils::eigenToCv(R_again);
      tf2::Matrix3x3 tf2_rot_mat(
        R_again_cv .at<double>(0, 0), R_again_cv .at<double>(0, 1), R_again_cv .at<double>(0, 2),
        R_again_cv .at<double>(1, 0), R_again_cv .at<double>(1, 1), R_again_cv .at<double>(1, 2),
        R_again_cv .at<double>(2, 0), R_again_cv .at<double>(2, 1), R_again_cv .at<double>(2, 2));
      tf2::Quaternion tf2_quaternion;
      tf2_rot_mat.getRotation(tf2_quaternion);

      geometry_msgs::msg::PoseStamped camera_frame_pose;
      camera_frame_pose.header = camera_units->header;
      camera_frame_pose.pose.orientation = tf2::toMsg(tf2_quaternion);
      camera_frame_pose.pose.position = camera_armor.pose.position;

      geometry_msgs::msg::PoseStamped odom_frame_pose;
      odom_frame_pose.header.stamp = camera_units->header.stamp;
      odom_frame_pose.header.frame_id = target_frame_;

      try
      {
        tf2_buffer_->transform(camera_frame_pose, odom_frame_pose, target_frame_);
      }
      catch (const tf2::TransformException &ex)
      {
        RCLCPP_WARN(this->get_logger(), "TF2 Transform Failure: %s.", ex.what());
      }
      catch (...)
      {
        RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
      }

      for (const auto& camera_pose : camera_armor.ippe_poses)
      {
        geometry_msgs::msg::PoseStamped camera_frame_pose;
        camera_frame_pose.header = camera_units->header;
        camera_frame_pose.pose = camera_pose;

        geometry_msgs::msg::PoseStamped odom_frame_pose;
        odom_frame_pose.header.stamp = camera_units->header.stamp;
        odom_frame_pose.header.frame_id = target_frame_;

        try
        {
          tf2_buffer_->transform(camera_frame_pose, odom_frame_pose, target_frame_);
        }
        catch (const tf2::TransformException &ex)
        {
          RCLCPP_WARN(this->get_logger(), "TF2 Transform Failure: %s.", ex.what());
        }
        catch (...)
        {
          RCLCPP_ERROR(this->get_logger(), "TF2 Transform Error.");
        }

        odom_armor.ippe_poses.emplace_back(odom_frame_pose.pose);
      }

      odom_armor.label = camera_armor.label;
      odom_armor.size = camera_armor.size;
      odom_armor.pose = odom_frame_pose.pose;
      odom_unit.armors.emplace_back(odom_armor);                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       
      }
    }

    if (odom_units.units.empty())
    {
      RCLCPP_WARN(this->get_logger(), "Odom Units is empty.");
      return;
    }

    pub_odom_units_->publish(odom_units);
  }
}

void BaSolver::cameraInfoCallback(
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg)
{
  camera_info_.camera_matrix.at<double>(0, 0) = camera_info_msg->k[0];
  camera_info_.camera_matrix.at<double>(0, 1) = camera_info_msg->k[1];
  camera_info_.camera_matrix.at<double>(0, 2) = camera_info_msg->k[2];
  camera_info_.camera_matrix.at<double>(1, 0) = camera_info_msg->k[3];
  camera_info_.camera_matrix.at<double>(1, 1) = camera_info_msg->k[4];
  camera_info_.camera_matrix.at<double>(1, 2) = camera_info_msg->k[5];
  camera_info_.camera_matrix.at<double>(2, 0) = camera_info_msg->k[6];
  camera_info_.camera_matrix.at<double>(2, 1) = camera_info_msg->k[7];
  camera_info_.camera_matrix.at<double>(2, 2) = camera_info_msg->k[8];
  camera_info_.dist_coeffs  = camera_info_msg->d;
  camera_info_.image_height = camera_info_msg->height;
  camera_info_.image_width  = camera_info_msg->width;
}
//四元数转换欧拉角
Eigen::Vector3d BaSolver::rotationMatrixToRPY(const Eigen::Matrix3d &R) 
{
  // Transform to camera frame
  Eigen::Quaterniond q(R);
  // Get armor yaw
  tf2::Quaternion tf_q(q.x(), q.y(), q.z(), q.w());
  Eigen::Vector3d rpy;
  tf2::Matrix3x3(tf_q).getRPY(rpy[0], rpy[1], rpy[2]);
  return rpy;
}
//先验用来选择正确的旋转向量
void BaSolver::sortPnPResult(const autoaim_sys_interfaces::msg::Armor &camera_armor,std::vector<cv::Mat> &rvecs,std::vector<cv::Mat> &tvecs) const 
{
  constexpr float PROJECT_ERR_THRES = 3.0;
  const cv::Mat OpenCV_2_REP103 = (cv::Mat_<double>(3,3)
      << 0,0,1,
        -1,0,0,
         0,-1,0);
  Eigen::Matrix3d R_ros = utils::cvToEigen(OpenCV_2_REP103);
  // 获取这两个解
  cv::Mat &rvec1 = rvecs.at(0);
  cv::Mat &tvec1 = tvecs.at(0);
  cv::Mat &rvec2 = rvecs.at(1);
  cv::Mat &tvec2 = tvecs.at(1);

  // 将旋转向量转换为旋转矩阵
  cv::Mat R1_cv, R2_cv;
  cv::Rodrigues(rvec1, R1_cv);
  cv::Rodrigues(rvec2, R2_cv);

  // 转换为Eigen矩阵
  Eigen::Matrix3d R1 = utils::cvToEigen(R1_cv);
  Eigen::Matrix3d R2 = utils::cvToEigen(R2_cv);

  // 计算云台系下装甲板的RPY角
  auto rpy1 = rotationMatrixToRPY(R_camera_gimbal * R_ros * R1);
  auto rpy2 = rotationMatrixToRPY(R_camera_gimbal * R_ros * R2);

  // 提取三维点
  std::vector<cv::Point3f> obj_pts;
  for (const auto& pt : camera_armor.object_points) 
  {
    obj_pts.emplace_back(pt.x, pt.y, pt.z);
  }
  // 提取二维像素点
  std::vector<cv::Point2f> img_pts;
  for (size_t i = 0; i + 1 < camera_armor.armor_angle_points.size(); i += 2) 
  {
    img_pts.emplace_back(camera_armor.armor_angle_points[i],camera_armor.armor_angle_points[i + 1]);
  }

  double error1 = pnp_solver_->calculateReprojectionError(
          obj_pts,img_pts, rvec1, tvec1,camera_info_.camera_matrix,camera_info_.dist_coeffs,camera_armor.size);
  double error2 = pnp_solver_->calculateReprojectionError(
          obj_pts,img_pts, rvec2, tvec2,camera_info_.camera_matrix,camera_info_.dist_coeffs,camera_armor.size);
  
  if ((error2 / error1 > PROJECT_ERR_THRES) || (rpy1[0] > 10 * 180 / M_PI) ||(rpy2[0] > 10 * 180 / M_PI)) 
  {
    return;
  }

  double angle = (camera_armor.l_angle + camera_armor.l_angle) / 2;
  if ((angle > 0 && rpy1[2] > 0 && rpy2[2] < 0) ||(angle < 0 && rpy1[2] < 0 && rpy2[2] > 0)) 
  {
    std::swap(rvec1, rvec2);
    std::swap(tvec1, tvec2);
  }
}

void BaSolver::declareParams()
{
  try
  {
    using ParamsMap = std::map<std::string, rclcpp::ParameterValue>;
    using P = rclcpp::ParameterValue;

    const ParamsMap params{
      {"sub_camera_units_topic_name",           P("/recognition_package/autoaim/camera/units")},
      {"pub_odom_units_topic_name",             P("/ba/odom/units")},
      {"source_frame",                          P("camera_frame")},
      {"target_frame",                          P("odom_frame")},
    };

    declare_parameters("", params);
  }
  catch(const rclcpp::exceptions::UninitializedStaticallyTypedParameterException& e)
  {
    RCLCPP_ERROR(get_logger(), "Declare Params error: %s", e.what());
    exit(101);
  }
  
}

void BaSolver::loadParams()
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

}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::basolver::BaSolver)