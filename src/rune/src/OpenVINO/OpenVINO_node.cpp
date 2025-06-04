#include "OpenVINO/OpenVINO_node.hpp"

namespace rune 
{
OpenVINO_node::OpenVINO_node(const rclcpp::NodeOptions &options) :
rclcpp::Node("OpenVINO_node", options)
{
  RCLCPP_INFO(this->get_logger(), "OpenVINO_node start ...");
  declareParams();
  RCLCPP_INFO(this->get_logger(), "declareParams finished");

  //创建推理核与R识别
  //TODO:加入参数中
  openvino_engine_target_ = std::make_unique<OpenVINO_rune>(target_model_path_, cv::Size(640,640), 0.7, false);
  if (!openvino_engine_target_)
  {
    RCLCPP_ERROR(get_logger(), "openvino_engine_target_ is empty ptr");
  }
  ros_sub_channels_ -> camera_info_sub_ = this -> create_subscription<sensor_msgs::msg::CameraInfo>(
    ros_sub_topic_->camera_info_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&OpenVINO_node::CameraInfoCallback, this, std::placeholders::_1)
  );
  ros_sub_channels_-> img_sub_ = this -> create_subscription<sensor_msgs::msg::Image>(
    ros_sub_topic_->raw_img_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&OpenVINO_node::ImgCallback, this, std::placeholders::_1)
  );
  
  RCLCPP_INFO(this->get_logger(), "create_subscription finished");

  ros_pub_channels_ -> fanblade_pub_ = this -> create_publisher<rune_sys_interfaces::msg::Fanblade>(
    ros_pub_topic_ -> rec_info_topic_, 10);

  using std::chrono_literals::operator""ms;
  status_timer_ = 
    this->create_wall_timer(200ms, std::bind(&OpenVINO_node::updateNodeStatus, this));
  const int node_status = this->declare_parameter<int>("NodeStatus", 1);
  node_status_ = (node_status == 1) ? NodeStatus::ON_ACTIVATE : NodeStatus::ON_DEACTIVATE;

  if(debug_) {
    RCLCPP_WARN(this-> get_logger(), "Rune-Debug Mode start, Initializing debug-pub channels");
    ros_pub_channels_ ->debug_raw_img_pub_ = 
      image_transport::create_publisher(this, ros_pub_topic_ ->raw_img_topic);
    ros_pub_channels_ ->debug_rec_img_pub_ = 
      image_transport::create_publisher(this, ros_pub_topic_ ->rec_img_topic_);
    ros_pub_channels_->debug_pnp_x_pub_ =
      this->create_publisher<std_msgs::msg::Float64>("rune/openvino/debug_pnp_x", rclcpp::SensorDataQoS());
    ros_pub_channels_->debug_pnp_y_pub_ =
      this->create_publisher<std_msgs::msg::Float64>("rune/openvino/debug_pnp_y", rclcpp::SensorDataQoS());
    ros_pub_channels_->debug_pnp_z_pub_ =
      this->create_publisher<std_msgs::msg::Float64>("rune/openvino/debug_pnp_z", rclcpp::SensorDataQoS());
    if (!recorder_->open(ament_index_cpp::get_package_share_directory("rune") + "record.avi",
                         cv::VideoWriter::fourcc('M', 'J', 'P', 'G'),
                         30.0,
                         cv::Size(camera_info_->image_width_, camera_info_->image_height_)))
    {
      RCLCPP_ERROR(this->get_logger(), "Recorder failed to open !");
    }
    RCLCPP_INFO(this->get_logger(), "End of Initializing debug-pub channels");
    using std::chrono_literals::operator""ms;
    time_ = this->create_wall_timer(100ms, std::bind(&OpenVINO_node::updateParams, this));
  } else
  {
    RCLCPP_WARN(this->get_logger(), "Release Mode");
    time_ = this->create_wall_timer(100ms, std::bind(&OpenVINO_node::updateParams, this));
  }
  }

  void OpenVINO_node::updateNodeStatus()
  {
    const int node_status = this->get_parameter("NodeStatus").as_int();
    // RCLCPP_INFO(this->get_logger(), "NodeStatus_: %d", node_status_);
    // RCLCPP_INFO(this->get_logger(), "NodeStatus: %d", node_status);
    const NodeStatus next_node_status =
      (node_status == 1) ? NodeStatus::ON_ACTIVATE : NodeStatus::ON_DEACTIVATE;
    // RCLCPP_INFO(this->get_logger(), "NodeStatus changed to %d", next_node_status);
    if (node_status_ != next_node_status)
    {
      if (next_node_status == NodeStatus::ON_ACTIVATE)
      {
        ros_sub_channels_->img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
          ros_sub_topic_->raw_img_topic_,
          rclcpp::SensorDataQoS(),
          std::bind(&OpenVINO_node::ImgCallback, this, std::placeholders::_1));

        ros_sub_channels_->camera_info_sub_ =
          this->create_subscription<sensor_msgs::msg::CameraInfo>(
            ros_sub_topic_->camera_info_topic_,
            rclcpp::SensorDataQoS(),
            std::bind(&OpenVINO_node::CameraInfoCallback, this, std::placeholders::_1));
            RCLCPP_WARN(this->get_logger(), "OpenVINO node status is activated.");
      } else
      {
        ros_sub_channels_->img_sub_->clear_on_new_intra_process_message_callback();
        ros_sub_channels_->img_sub_.reset();
        ros_sub_channels_->camera_info_sub_->clear_on_new_intra_process_message_callback();
        ros_sub_channels_->camera_info_sub_.reset();

        RCLCPP_WARN(this->get_logger(), "OpenVINO node status is deactivated.");
      }
      node_status_ = next_node_status;
    }
  }

  OpenVINO_node::~OpenVINO_node()
  {
    RCLCPP_WARN(this->get_logger(), "Rune-OpenVINO recognitionNode ended ...");
  }

  OpenVINO_node::RuneRotationStatue OpenVINO_node::judgeRotation(Eigen::Vector2f now_vec,Eigen::Vector2f last_vec) {
      if(last_vec_== Eigen::Vector2f(0,0) || now_vec_ == Eigen::Vector2f(0,0) ) return RuneRotationStatue::NONE;
      float cross_product = openvino_engine_target_->CrossMultplication(now_vec, last_vec);
      if(cross_product > 0){
        return RuneRotationStatue::CW;
      }else return RuneRotationStatue::CCW;
    return RuneRotationStatue::NONE;
  }

  void OpenVINO_node::ImgCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg){
    /* opencv camera-frame to ros2 camera-frame */

    const cv::Mat OpenCV_2_REP103 = (cv::Mat_<double>(3, 3) << 
       0, 0, 1, 
      -1, 0, 0, 
       0,-1, 0
    );
    const rclcpp::Time start_img_callback = this->now();

    *img_raw_ = cv_bridge::toCvShare(msg, "bgr8")->image;
    cv::cvtColor(*img_raw_, *img_bin_, cv::COLOR_BGR2GRAY);

    if(debug_)
    {
      *img_rec_ = img_raw_-> clone();
    }

    PosePoints targets_info;
    try
    {
      targets_info = openvino_engine_target_->detect(*img_raw_);
      // openvino_engine_target_->optimizePoints(targets_info.keypoints, *img_bin_);
      // openvino_engine_target_->draw_pose(*img_rec_, targets_info, cv::Scalar(0, 5, 255));

      if(targets_info.keypoints.size() == 0 || targets_info.box.empty()){
        RCLCPP_ERROR(this->get_logger(), "No rune detected");
      }
    } catch (const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "OpenVINO_node::detect() failed: %s", e.what());
      return;
    }
    // RCLCPP_INFO(this->get_logger(), "detect finished");

    fanblade_->center_ = targets_info.keypoints[0];
  
    // TODO: 判断点的精确度，选点解pnp
    for(int i = 0; i < 8 ;i++) {
      fanblade_->pnp_detection_points_3D_[i] = world_points_list_target[i+1];
      fanblade_->pnp_detection_points_2D_[i] = cv::Point2f(targets_info.keypoints[i+1].x, targets_info.keypoints[i+1].y);
    }

    //找R标
    // // r_detecter_->setTarget(fanblade_->center_);
    // try
    // {
    //   r_detecter_->FindR(img_raw_R);
    //   // RCLCPP_INFO(this->get_logger(), "water_light: %d",r_detecter.waterfall_light_and_Rs_->size());
    //   // RCLCPP_INFO(this->get_logger(), "hierarchies_size: %d",r_detecter.hierarchies_->size());
    // } catch (const std::exception& e)
    // {
    //   RCLCPP_ERROR(this->get_logger(), "OpenVINO_node::FindR() failed: %s", e.what());
    //   return;
    // }
    // r_detecter.draw_WaterfallLight_Rs(*img_rec_, *r_detecter.waterfall_light_and_Rs_);

    try
    {
      solvepose_->solvePnP(fanblade_->pnp_detection_points_3D_,
                           fanblade_->pnp_detection_points_2D_,
                           fanblade_->r_vec_,
                           fanblade_->t_vec_, *img_rec_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "Rune-SolvePnp Error: %s", e.what());
      return;
    }

    const cv::Mat t_vec_REP_103   = OpenCV_2_REP103 * fanblade_->t_vec_;
    const cv::Mat r_vec_REP_103   = OpenCV_2_REP103 * fanblade_->r_vec_;
    fanblade_->center_3D_.x       = t_vec_REP_103.at<double>(0) / 1.0e3;
    fanblade_->center_3D_.y       = t_vec_REP_103.at<double>(1) / 1.0e3;
    fanblade_->center_3D_.z       = t_vec_REP_103.at<double>(2) / 1.0e3;

    cv::Mat r_mat;
    cv::Rodrigues(r_vec_REP_103, r_mat);

    rune_sys_interfaces::msg::Fanblade fanblade_msg;
    fanblade_msg.header.stamp               = msg->header.stamp;
    fanblade_msg.header.frame_id            = "camera_frame";
    fanblade_msg.fanblade_center.position.x = fanblade_->center_3D_.x;
    fanblade_msg.fanblade_center.position.y = fanblade_->center_3D_.y;
    fanblade_msg.fanblade_center.position.z = fanblade_->center_3D_.z;
    Eigen::Matrix<double, 3, 1> r_center(0, rune_params_->RuneRadius, rune_params_->RHeight);
    RCLCPP_INFO(this->get_logger(), "r_center: %f %f %f", r_center(0), r_center(1), r_center(2));
    Eigen::Matrix3d rotation_matrix{
      {r_mat.at<double>(0, 0), r_mat.at<double>(0, 1), r_mat.at<double>(0, 2)},
      {r_mat.at<double>(1, 0), r_mat.at<double>(1, 1), r_mat.at<double>(1, 2)},
      {r_mat.at<double>(2, 0), r_mat.at<double>(2, 1), r_mat.at<double>(2, 2)}
    };
    Eigen::Matrix<double, 3, 1> translation_vec(t_vec_REP_103.at<double>(0, 0),
                                                t_vec_REP_103.at<double>(1, 0),
                                                t_vec_REP_103.at<double>(2, 0));
    Eigen::Matrix<double, 3, 1> r_center_camera_frame =
      rotation_matrix * r_center + translation_vec;

    Eigen::Matrix<double, 3, 1> n_vec_world_frame {0, 0, 1};
    Eigen::Matrix<double, 3, 1> n_vec_camera_frame = 
      rotation_matrix * n_vec_world_frame + translation_vec;

    fanblade_msg.plane_normal_vec[0] = n_vec_camera_frame(0);
    fanblade_msg.plane_normal_vec[1] = n_vec_camera_frame(1);
    fanblade_msg.plane_normal_vec[2] = n_vec_camera_frame(2);
    fanblade_msg.r_center.position.x = r_center_camera_frame(0) / 1.0e3;
    fanblade_msg.r_center.position.y = r_center_camera_frame(1) / 1.0e3;
    fanblade_msg.r_center.position.z = r_center_camera_frame(2) / 1.0e3;
    fanblade_msg.t_vec[0]            = t_vec_REP_103.at<double>(0, 0);
    fanblade_msg.t_vec[1]            = t_vec_REP_103.at<double>(1, 0);
    fanblade_msg.t_vec[2]            = t_vec_REP_103.at<double>(2, 0);
    tf2::Matrix3x3 tf2_rot_mat(
      r_mat.at<double>(0, 0), r_mat.at<double>(0, 1), r_mat.at<double>(0, 2),
      r_mat.at<double>(1, 0), r_mat.at<double>(1, 1), r_mat.at<double>(1, 2),
      r_mat.at<double>(2, 0), r_mat.at<double>(2, 1), r_mat.at<double>(2, 2)
    );
    tf2::Quaternion tf2_quaternion;
    tf2_rot_mat.getRotation(tf2_quaternion);
    fanblade_msg.quaternion.orientation = tf2::toMsg(tf2_quaternion);
      
    /* RuneRotation: 0->NONE 1->CW 2->CCW */
    //目前识别效果对于识别旋转方向来说，比较不稳定，保险起见十帧取一个差值
    now_vec_ = Eigen::Vector2f(fanblade_->pnp_detection_points_2D_[5].x-fanblade_->pnp_detection_points_2D_[7].x, fanblade_->pnp_detection_points_2D_[5].y-fanblade_->pnp_detection_points_2D_[7].y);
    if(rotation_count_ == 10) {
      rotation_count_ = 0;
      rune_rotation_ = judgeRotation(last_vec_, now_vec_);
      last_vec_ = now_vec_;
    }
    rotation_count_+=1;

    if (rune_rotation_ == RuneRotationStatue::NONE) {
      RCLCPP_WARN(this->get_logger(),"rune rotation state is none!");
      return;
    }
    else if (last_rune_rotation_ != rune_rotation_) {
      error_rotation_count_++;
      fanblade_msg.rotation = last_rune_rotation_ == RuneRotationStatue::CW ? 1u : 2u;
      if (error_rotation_count_ > 25) {
        RCLCPP_ERROR(this->get_logger(), "shit!");
        fanblade_msg.rotation = rune_rotation_ == RuneRotationStatue::CW ? 1u : 2u;
        last_rune_rotation_ = rune_rotation_;
        error_rotation_count_ = 0;
      }
    }
    else { 
      error_rotation_count_ = 0;
      fanblade_msg.rotation = rune_rotation_ == RuneRotationStatue::CW ? 1u : 2u;
    }

    const auto end_img_callback = this->now();
    timecost_->ImgCallback_cost =
      (end_img_callback - start_img_callback).to_chrono<std::chrono::milliseconds>();

    // /* send rune-fanblade msg */
    // ros_pub_channels_->fanblade_pub_->publish(fanblade_msg);

    if(debug_) {
      if (debug_params_->raw_img_)
      {
        ros_pub_channels_->debug_raw_img_pub_.publish(
        cv_bridge::CvImage(msg->header, "bgr8", *img_raw_).toImageMsg());
      }
      if (debug_params_->show_pnp){
        std_msgs::msg::Float64 pnp_x_msg;
        pnp_x_msg.data = fanblade_->center_3D_.x;
        std_msgs::msg::Float64 pnp_y_msg;
        pnp_y_msg.data = fanblade_->center_3D_.y;
        std_msgs::msg::Float64 pnp_z_msg;
        pnp_z_msg.data = fanblade_->center_3D_.z;
        ros_pub_channels_->debug_pnp_x_pub_->publish(pnp_x_msg);
        ros_pub_channels_->debug_pnp_y_pub_->publish(pnp_y_msg);
        ros_pub_channels_->debug_pnp_z_pub_->publish(pnp_z_msg);
        cv::drawFrameAxes(*img_rec_,
                          camera_info_->camera_matrix_,
                          camera_info_->dist_coeffs_,
                          fanblade_->r_vec_,
                          fanblade_->t_vec_,
                          50,
                          7);
      }
      if(debug_params_->rec_img_){
        openvino_engine_target_->draw_pose(*img_rec_, targets_info, cv::Scalar(0, 255, 0));
        // cv::rectangle(*img_rec_, r_detecter_->R_->Rect_, cv::Scalar(0, 255, 0), 2);
        ros_pub_channels_->debug_rec_img_pub_.publish(
          cv_bridge::CvImage(msg->header, "bgr8", *img_rec_).toImageMsg());
      }
    }
  }

  void OpenVINO_node::CameraInfoCallback(
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info_msg)
  {
    camera_info_->camera_matrix_.at<double>(0, 0) = camera_info_msg->k[0];
    camera_info_->camera_matrix_.at<double>(0, 1) = camera_info_msg->k[1];
    camera_info_->camera_matrix_.at<double>(0, 2) = camera_info_msg->k[2];
    camera_info_->camera_matrix_.at<double>(1, 0) = camera_info_msg->k[3];
    camera_info_->camera_matrix_.at<double>(1, 1) = camera_info_msg->k[4];
    camera_info_->camera_matrix_.at<double>(1, 2) = camera_info_msg->k[5];
    camera_info_->camera_matrix_.at<double>(2, 0) = camera_info_msg->k[6];
    camera_info_->camera_matrix_.at<double>(2, 1) = camera_info_msg->k[7];
    camera_info_->camera_matrix_.at<double>(2, 2) = camera_info_msg->k[8];
  
    camera_info_->dist_coeffs_  = camera_info_msg->d;
    camera_info_->image_width_  = camera_info_msg->width;
    camera_info_->image_height_ = camera_info_msg->height;
  
    solvepose_->update(camera_info_->camera_matrix_, camera_info_->dist_coeffs_);
  }
}; // namespace rune
#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rune::OpenVINO_node)