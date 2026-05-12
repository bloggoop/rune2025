#include "prediction/prediction_node.hpp"

#include <rclcpp/node_options.hpp>
#include <rune_sys_interfaces/msg/detail/fanblade__struct.hpp>
#include "autoaim_sys_interfaces/msg/tracked_rune.hpp"
#include <opencv2/core/eigen.hpp>  


namespace rune
{
PredictionNode::PredictionNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("PredictionNode", options)
{
  declareParams();
  checkParams();
  RCLCPP_WARN(this->get_logger(), "Rune-PredictionNode start ...");
  RCLCPP_WARN(this->get_logger(), "Fanblades-Buffer queue length: %d", QUEUE_LENGTH);

  std::unique_ptr<RuneOdomSolver> rune_odom_solver = std::make_unique<RuneOdomSolver>(QUEUE_LENGTH);
  rune_bullet_solve_ =  std::make_shared<rm::BulletSolve<double>>(rune_bullet_params_);

  sub_fanblade_ = this->create_subscription<rune_sys_interfaces::msg::Fanblade>(
    fanblade_sub_topic_name_, 10,
    std::bind(&PredictionNode::fanbladeCallback, this, std::placeholders::_1));

  pub_target_ =
    this->create_publisher<rune_sys_interfaces::msg::Target>(target_pub_topic_name_, 10);
  
  pub_pre_ready_ =
    this->create_publisher<std_msgs::msg::Bool>(pre_ready_pub_name_, 10);

  pub_allow_shoot_ = 
    this->create_publisher<std_msgs::msg::Float64>(allow_shoot_pub_name_, rclcpp::SensorDataQoS());

  using std::chrono_literals::operator""ms;
  status_timer_ = 
    this->create_wall_timer(200ms, std::bind(&PredictionNode::getNodeStatus, this));
  const int node_status = this->declare_parameter<int>("NodeStatus", 1);

  rune_statue_str_ = this->declare_parameter<std::string>("autoaim_mode", "normal");

  if (debug_)
  {
    pub_debug_angle_ = this->create_publisher<std_msgs::msg::Float64>(
      angle_debug_pub_topic_name_, rclcpp::SensorDataQoS());
    pub_debug_omega_ = this->create_publisher<std_msgs::msg::Float64>(
      omega_debug_pub_topic_name_, rclcpp::SensorDataQoS());
    pub_debug_pre_x_ = this->create_publisher<std_msgs::msg::Float64>(
      pre_x_debug_pub_name_, rclcpp::SensorDataQoS());
    pub_debug_pre_y_ = this->create_publisher<std_msgs::msg::Float64>(
      pre_y_debug_pub_name_, rclcpp::SensorDataQoS());
    pub_debug_pre_z_ = this->create_publisher<std_msgs::msg::Float64>(
      pre_z_debug_pub_name_, rclcpp::SensorDataQoS());

    odom_fanblade_x_pub_ = 
      this->create_publisher<std_msgs::msg::Float64>("/rune/debug/odom/fanblade/x", 10);

    odom_fanblade_y_pub_ = 
      this->create_publisher<std_msgs::msg::Float64>("/rune/debug/fanblade/odom/y", 10);

    odom_fanblade_z_pub_ = 
      this->create_publisher<std_msgs::msg::Float64>("/rune/debug/odom/fanblade/z", 10);

    pre_angle_pub_ = 
      this->create_publisher<std_msgs::msg::Float64>("/rune/pre_angle", 10);

    now_angle_pub_ =
      this->create_publisher<std_msgs::msg::Float64>("/rune/now_angle", 10);
  }
}

PredictionNode::~PredictionNode()
{
  RCLCPP_WARN(this->get_logger(), "Rune-PredictionNode ended ...");
}

void PredictionNode::getNodeStatus()
{
  rune_statue_str_ = this->get_parameter("autoaim_mode").as_string();
  updateParams();
  try
  {
    if (last_rune_state_str_ != rune_statue_str_ &&
      (last_rune_state_str_ == "big" || last_rune_state_str_ == "small"))
    {
      RCLCPP_ERROR(this->get_logger(), "rune exit, reset predictor_ceres_");
      reset();
      predictor_ceres_->reset();  
    }
    last_rune_state_str_ = rune_statue_str_;

    std_msgs::msg::Bool pre_ready;
    pre_ready.data = pre_ready_;
    pub_pre_ready_->publish(pre_ready);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Get autoaim_mode error: %s", e.what());
  }
}


void PredictionNode::fanbladeCallback(
  const rune_sys_interfaces::msg::Fanblade::ConstSharedPtr & fanblade_msg)
{
  if (error_prediction_count_ >= 10)
  {
    reset();
    error_prediction_count_ = 0;
    RCLCPP_WARN(this->get_logger(), "error prediction count >= 10, it will reset.");
    return;
  }

  /* -------------------------------------- Judge Rune Statue ------------------------------------- */
  if (rune_statue_str_ == "normal" || rune_statue_str_ == "autoaim")
  {
    return;
  }
  else if (rune_statue_str_ == "big" || rune_statue_str_ == "small")
  {
    rune_statue_ = rune_statue_str_ == "big" ? RuneStatue::BIG : RuneStatue::SMALL;
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Autoaim Error!");
    return;
  }



  /* ---------------------------------- Deal with Angle and time ---------------------------------- */
  rune_rotation_statue_ = fanblade_msg->rotation == 1u ? RuneRotationStatue::CW : RuneRotationStatue::CCW;
  fanblade_id_          = fanblade_msg->fanblade_now_id;
  now_angle_            = fanblade_msg->now_angle;

  const Eigen::Vector3d fanblade_center_camera = {
    fanblade_msg->fanblade_center.x,
    fanblade_msg->fanblade_center.y,
    fanblade_msg->fanblade_center.z
  };
  const Eigen::Quaterniond world2camera(
    fanblade_msg->quaternion.orientation.w,
    fanblade_msg->quaternion.orientation.x,
    fanblade_msg->quaternion.orientation.y,
    fanblade_msg->quaternion.orientation.z);

  const Eigen::Matrix3d world2camera_rotation = world2camera.toRotationMatrix();

  const Eigen::Vector3d camera_point_mm = fanblade_center_camera * 1.0e3;

  const Eigen::Vector3d t_wc{
    fanblade_msg->t_vec[0],
    fanblade_msg->t_vec[1],
    fanblade_msg->t_vec[2]
  };
  const Eigen::Matrix<double, 3, 3> OpenCV_2_REP103 {{ 0, 0, 1},
                                                    {-1, 0, 0},
                                                    { 0,-1, 0}};
  Eigen::Vector3d fanblade_center_odom =
    OpenCV_2_REP103.transpose() *
    world2camera_rotation.transpose() *
    (camera_point_mm - t_wc);
  
  static bool fanblade_lpf_inited = false;
  static Eigen::Vector3d fanblade_center_lpf = Eigen::Vector3d::Zero();
  const double alpha_input = 0.2;   

  if (!fanblade_lpf_inited) {
    fanblade_center_lpf = fanblade_center_odom;
    fanblade_lpf_inited = true;
  } else {
    fanblade_center_lpf =
      alpha_input * fanblade_center_odom +
      (1.0 - alpha_input) * fanblade_center_lpf;
  }

  fanblade_center_odom = fanblade_center_lpf;

  if (debug_) {
    std_msgs::msg::Float64 fanblade_x;
    fanblade_x.data = fanblade_center_odom.x();
    odom_fanblade_x_pub_->publish(fanblade_x);

    std_msgs::msg::Float64 fanblade_y;
    fanblade_y.data = fanblade_center_odom.y();
    odom_fanblade_y_pub_->publish(fanblade_y);

    std_msgs::msg::Float64 fanblade_z;
    fanblade_z.data = fanblade_center_odom.z();
    odom_fanblade_z_pub_->publish(fanblade_z);
  }

  /* ROS2 time stamp to s */
  now_time_ = fanblade_msg->header.stamp.sec + fanblade_msg->header.stamp.nanosec * 1.0e-9;

  if (!pre_init_) {
    begin_time_ = now_time_;
    pre_init_ = true;
    last_angle_ = angle_;
    deque_count_threshold_ = BUFFER_LENGTH / QUEUE_LENGTH;
  }

  if (rune_statue_str_ == "big") {
    fanblade_id_ = fanblade_msg->fanblade_now_id;

    double angle_tmp = angle_ ;

    if (time_sequence_->size() != QUEUE_LENGTH && buffer_count_ < deque_count_threshold_) {
      time_sequence_->push_back(now_time_ - begin_time_);
      angle_sequence_->push_back(angle_tmp);

      if (buffer_count_ == 0) return;
    }
    else if (time_sequence_->size() == QUEUE_LENGTH && buffer_count_ < deque_count_threshold_) {
      std::copy(time_sequence_->begin(), time_sequence_->end(),
                time_buffer_->begin() + buffer_count_ * QUEUE_LENGTH);
      std::copy(angle_sequence_->begin(), angle_sequence_->end(),
                angle_buffer_->begin() + buffer_count_ * QUEUE_LENGTH);

      buffer_count_++;
      time_sequence_->clear();
      angle_sequence_->clear();

      time_sequence_->push_back(now_time_ - begin_time_);
      angle_sequence_->push_back(angle_tmp);
      return;
    }
    else if (buffer_count_ == deque_count_threshold_) {
      buffer_count_ += 1;
    }

    if (buffer_count_ < deque_count_threshold_) return;

    int zero_count = std::count(time_buffer_->begin(), time_buffer_->end(), 0.0);
    if (zero_count > 1)
    {
      RCLCPP_WARN(this->get_logger(), "Buffer has zero data, zore count: %d, pass predict.", zero_count);
      return;
    }

    if (angle_buffer_->size() != BUFFER_LENGTH && rune_statue_ == RuneStatue::BIG)
    {
      RCLCPP_INFO(this->get_logger(), "Buffer-length isn't full, pass predict.");
      return;
    }
  }

  /* -------------------------------------- Start predicting -------------------------------------- */
  std::copy(fanblade_msg->t_vec.begin(), fanblade_msg->t_vec.end(), world2camera_t_vec_.begin());

  predictor_ceres_->update((*angle_buffer_), (*time_buffer_));


  constexpr int max_iter = 10;
  constexpr double fly_time_eps = 1e-4;

  double pitch = 0.0;

  const double rune_radius = predict_params_->rune_radius_;

  Eigen::Vector3d rune_center_odom;
  rune_center_odom.x() = fanblade_center_odom.x() - rune_radius * std::cos(now_angle_);
  rune_center_odom.y() = fanblade_center_odom.y() - rune_radius * std::sin(now_angle_);
  rune_center_odom.z() = fanblade_center_odom.z();

  const double omega = predictor_ceres_->getOmega();

  double bullet_flight_time_raw = bullet_fly_time_;
  if (bullet_flight_time_raw < 1e-4)
  {
    bullet_flight_time_raw = 0.10;
  }

  Eigen::Vector3d hit_point_odom = fanblade_center_odom;

  for (int iter = 0; iter < max_iter; ++iter)
  {
    const double last_bullet_flight_time_raw = bullet_flight_time_raw;

    const double predict_time =
      last_bullet_flight_time_raw +
      predict_params_->time_offset_;

    const double predict_angle =
      now_angle_ + omega * predict_time + predict_params_->pre_angle_offset_;

    hit_point_odom.x() =
      rune_center_odom.x() + rune_radius * std::cos(predict_angle);

    hit_point_odom.y() =
      rune_center_odom.y() + rune_radius * std::sin(predict_angle);

    hit_point_odom.z() =
      rune_center_odom.z();

    const double horizontal_dist = std::sqrt(
      hit_point_odom.x() * hit_point_odom.x() +
      hit_point_odom.y() * hit_point_odom.y());

    const auto target_Rune_p =
      rm::BulletSolve<double>::Point2D{
        horizontal_dist,
        hit_point_odom.z()
      };

    const auto calcresult_Rune = rune_bullet_solve_->calcTheta(target_Rune_p);

    if (!calcresult_Rune)
    {
      RCLCPP_WARN(
        this->get_logger(),
        "[RuneBullet] calcTheta failed, iter = %d, dist = %.4f, z = %.4f",
        iter,
        horizontal_dist,
        hit_point_odom.z());

      return;
    }

    bullet_flight_time_raw = calcresult_Rune->bullet_flight_time.count();
    float pitch = calcresult_Rune->theta;

    const double fly_time_diff =
      std::abs(bullet_flight_time_raw - last_bullet_flight_time_raw);

    if (fly_time_diff < fly_time_eps)
    {
      break;
    }
  }

  bullet_fly_time_ = bullet_flight_time_raw + predict_params_->time_offset_;

  try
  {
    if (rune_statue_str_ == "big") {
      pre_angle_ = predictor_ceres_->bigPredict(now_time_ - begin_time_, bullet_fly_time_, angle_);

      if (!predictor_ceres_->big_rune_pre_ready_) {
        RCLCPP_INFO(this->get_logger(), "reset predictor_ceres_");
        reset();
        return;
      }
    }
    else if (rune_statue_str_ == "small") {
      // RCLCPP_INFO(this->get_logger(),"%lf",bullet_fly_time);
      pre_angle_ = predictor_ceres_->smallPredict(bullet_fly_time_);
    }

    if (!std::isnormal(pre_angle_))
    {
      RCLCPP_WARN(this->get_logger(), "pre_angle_ is not normal:%lf", pre_angle_);
      error_prediction_count_++;
      return;
    }

    if (pre_angle_ > 180.0 / 180.0 * M_PI)
    {
      predictor_ceres_->big_rune_pre_ready_ = false;
      RCLCPP_WARN(
        this->get_logger(),
        "pre_angle_ is too big, pre_angle: %lf, angle_: %lf, now_angle_: %lf, begin_time: %lf, now_time: %lf, pre_time: %lf, it will reset!",
        pre_angle_ / M_PI * 180.0,
        angle_ / M_PI * 180.0,
        now_angle_ / M_PI * 180.0,
        begin_time_,
        now_time_ - begin_time_,
        now_time_ - begin_time_ + bullet_fly_time_);
      error_prediction_count_++;
      return;
    }

    checkShoot();

    if (debug_) {
      std_msgs::msg::Float64 pre_angle;
      float pre_angle_location = pre_angle_ / M_PI * 180.0 + now_angle_ / M_PI * 180.0;
      if (pre_angle_location > 360) {
        pre_angle_location -= 360;
      }
      pre_angle.data = pre_angle_location;
      pre_angle_pub_->publish(pre_angle); 

      std_msgs::msg::Float64 now_angle_msg;
      float now_angle_location = now_angle_ / M_PI * 180.0;
      now_angle_msg.data = now_angle_location;
      now_angle_pub_->publish(now_angle_msg);

      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        200,
        "angle_(world)=%.3f rad, now_angle_(world)=%.3f rad, now_angle=%.3f rad",
        angle_, now_angle_, now_angle_);
    }

    inferencePose(target_pose_worldframe_, pre_angle_);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Rune-PredictionNode Error: %s", e.what());
    return;
  }

  pre_ready_ = true;

  /* --------------------------------- world_frame to camera_frame -------------------------------- */
  // const Eigen::Quaternion world2camera(
  //   fanblade_msg->quaternion.orientation.w,
  //   fanblade_msg->quaternion.orientation.x,
  //   fanblade_msg->quaternion.orientation.y,
  //   fanblade_msg->quaternion.orientation.z);

  // const Eigen::Matrix3d world2camera_rotation = world2camera.toRotationMatrix();

  Eigen::Matrix<double, 3, 1> world_point {
    target_pose_worldframe_.x,
    target_pose_worldframe_.y,
    target_pose_worldframe_.z
  };

  // const Eigen::Matrix<double, 3, 3> OpenCV_2_REP103 {{ 0, 0, 1},
  //                                                    {-1, 0, 0},
  //                                                    { 0,-1, 0}};

  world_point = OpenCV_2_REP103 * world_point;

  const Eigen::Matrix<double, 3, 1> t {
    world2camera_t_vec_[0],
    world2camera_t_vec_[1],
    world2camera_t_vec_[2]
  };

  Eigen::Matrix<double, 3, 1> target_pose_cameraframe = world2camera_rotation * world_point + t;

  target_pose_cameraframe[0] /= 1.0e3;
  target_pose_cameraframe[1] /= 1.0e3;
  target_pose_cameraframe[2] /= 1.0e3;

  /* ------------------------------------- building Target-msg ------------------------------------ */
  rune_sys_interfaces::msg::Target target_msg;
  target_msg.header.stamp = fanblade_msg->header.stamp;
  target_msg.header.frame_id = "camera_frame";
  target_msg.angle = pre_angle_ + now_angle_;
  target_msg.is_tracked = true;
  target_msg.pose.position.x = target_pose_cameraframe(0);
  target_msg.pose.position.y = target_pose_cameraframe(1);
  target_msg.pose.position.z = target_pose_cameraframe(2);
  target_msg.yaw=std::atan2(fanblade_center_odom.y(),fanblade_center_odom.x());
  target_msg.pitch= pitch;
  std_msgs::msg::Float64 allow_shoot;
  allow_shoot.data = (allow_shoot_ == true) ? 1.0 : 0.0;
  if (allow_shoot_) {
    allow_shoot_ = false;
  }

  pub_target_->publish(target_msg);
  pub_allow_shoot_->publish(allow_shoot);

  /* -------------------------------------------- debug ------------------------------------------- */
  if (debug_)
  {
    std_msgs::msg::Float64 omega_msg;
    omega_msg.data = predictor_ceres_->getOmega();
    pub_debug_omega_->publish(omega_msg);

    std_msgs::msg::Float64 pre_x;
    pre_x.data = target_pose_cameraframe[0];
    pub_debug_pre_x_->publish(pre_x);

    std_msgs::msg::Float64 pre_y;
    pre_y.data = target_pose_cameraframe[1];
    pub_debug_pre_y_->publish(pre_y);

    std_msgs::msg::Float64 pre_z;
    pre_z.data = target_pose_cameraframe[2];
    pub_debug_pre_z_->publish(pre_z);

    std_msgs::msg::Float64 angle_msg;
    angle_msg.data = angle_;
    pub_debug_angle_->publish(angle_msg);

    if (debug_record_data_)
    {
      recordData("./big-rune.csv", *time_buffer_, *angle_buffer_);
    }
  }
}

void PredictionNode::inferencePose(cv::Point3f & target_pose, const double dif_angle)
{
  const double angle = std::abs(dif_angle);
  const double R = predict_params_->rune_radius_;

  double x = R * std::sin(angle);
  double y = R * (1.0 - std::cos(angle));


  if (rune_rotation_statue_ == RuneRotationStatue::CCW)
  {
    x = -x;
  }

  target_pose.x = x;
  target_pose.y = y;
  target_pose.z = 0.0;
}

}  // namespace rune

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rune::PredictionNode)