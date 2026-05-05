#ifndef PREDICTION_NODE_HPP_
#define PREDICTION_NODE_HPP_

#include <message_filters/subscriber.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <mutex>
#include <Eigen/Eigen>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <queue>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <std_msgs/msg/detail/float64__struct.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string_view>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "../../fire_control_package/include/fire_control_package/bullet_solve.hpp"
#include "predictor-ceres.hpp"
#include "plane_solve.hpp"
#include "rune_sys_interfaces/msg/fanblade.hpp"
#include "rune_sys_interfaces/msg/target.hpp"
#include "autoaim_sys_interfaces/msg/tracked_rune.hpp"

namespace rune
{
  constexpr int QUEUE_LENGTH = 15;
  constexpr int BUFFER_LENGTH = 90;
  constexpr int DW = 10;

  /**
   * @brief 能量机关旋转状态 
   */
  enum class RuneRotationStatue
  {
    CW,   /**< 顺时针*/
    CCW,  /**< 逆时针*/
    NONE
  };

  class PredictionNode : public rclcpp::Node
  {
  public:
    PredictionNode(const rclcpp::NodeOptions & options);
    ~PredictionNode();

    void declareParams();

    void updateParams();

    void checkParams();

    void getNodeStatus();

    void fanbladeCallback(const rune_sys_interfaces::msg::Fanblade::ConstSharedPtr & fanblade_msg);

    void trackedRuneCallback(const autoaim_sys_interfaces::msg::TrackedRune::ConstSharedPtr msg);

    void rCenterOdomCallback(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg);


  private:
    bool debug_ = true;
    bool debug_record_data_ = true;
    bool outofvision_ = false;
    std::string rune_statue_str_;
    std::string last_rune_state_str_ = "normal"; 
    RuneStatue rune_statue_;
    RuneRotationStatue rune_rotation_statue_;
    std::mutex pw_mtx_;
    Eigen::Vector3d latest_pw_odom_{0.0, 0.0, 0.0};
    bool has_pw_odom_ = false;//odom
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_r_center_odom_;

    Eigen::Vector3d latest_r_center_odom_{0.0, 0.0, 0.0};
    bool has_r_center_odom_ = false;
    std::mutex r_center_odom_mtx_;
    struct PreParams {
      double rune_radius_ = 700.0;   /**< 能量机关半径（mm）*/
      double time_offset_ = 0.0;      /**< 时间偏移*/
      double pre_angle_offset_ =0.0 / 180.0 * M_PI;  /**< 预测角度偏移*/
    };

    double bullet_fly_time_ = 0.0;       /**< 预测时间（子弹飞行时间）*/
    uint8_t error_prediction_count_ = 0; /**< 预测错误计数*/
    int frame_count_ = 0;                /**< 帧计数*/
    int buffer_count_ = 0;               /**< 填充次数计数 */
    
    int fanblade_id_ = -1;
    int last_fanblade_id_ = -1;
    bool pre_init_ = false;
    int deque_count_threshold_;
    int jump_transformation_count_ = 0;

    bool pre_ready_ = false;
    bool shoot_ready_ = true;
    bool is_switch_ = false;
    double last_switch_time_ = 0.0;

    bool allow_shoot_ = false;
    double last_shoot_time_ = 0.0;
    double shoot_delay_time_ = 0.0;

    double angle_ = 0.0;      /**< 修正后的角度 rad*/
    double begin_time_ = 0.0; /**< 开始时间 ms*/
    double now_time_ = 0.0;   /**< 当前的时间 ms*/
    double angle_fix_ = 0.0;  /**< 修正后的角度增量 rad*/
    double now_angle_first_ = 0.0;  /**< 修正出的第一个叶片的旋转角 rad*/
    double now_angle_ = 0.0;  /**< 当前的角度 rad*/
    double last_time_ = 0.0;  /**< 上一帧的时间信息 ms*/
    double last_angle_ = 0.0; /**< 上一帧扇叶的角度 rad*/
    double pre_angle_ = 0;    /**< 预测角度增量 rad*/

    // int last_id_;
    // double last_angle_;
    std::vector<double> fanblade_angle_buffer_;
    std::deque<int>    delete_ids_;

    std::deque<double> last_angles_;    /**<上三帧角度容器，用于挑选出跳变前的角度 */
    std::array<double, 3> world2camera_t_vec_;

    cv::Point3f target_pose_worldframe_;

    using AngleBuffer = std::vector<double>;
    using TimeBuffer = std::vector<double>;

    std::shared_ptr<std::deque<double>> angle_sequence_ = std::make_shared<std::deque<double>>();
    std::shared_ptr<std::deque<double>> time_sequence_ = std::make_shared<std::deque<double>>();
    /* 修正后的角度缓冲，要求非负且递增，单位为 rad */
    std::shared_ptr<AngleBuffer> angle_buffer_ = std::make_shared<AngleBuffer>(BUFFER_LENGTH, 0.0);
    /* 修正后的时间缓冲，单位为 ms */
    std::shared_ptr<TimeBuffer> time_buffer_ = std::make_shared<TimeBuffer>(BUFFER_LENGTH, 0.0);

    rm::NewBulletSolve<double>::BulletSolveParams rune_bullet_params_ = rm::NewBulletSolve<double>::BulletSolveParams();
    std::shared_ptr<rm::NewBulletSolve<double, true, false>> rune_bullet_solve_;

    std::shared_ptr<PreParams> predict_params_ = std::make_shared<PreParams>(); 
    std::unique_ptr<rune::PredictorCeres<BUFFER_LENGTH>> predictor_ceres_ =
      std::make_unique<rune::PredictorCeres<BUFFER_LENGTH>>();
    // std::shared_ptr<rm::Predictor<QUEUE_LENGTH, >> predictor =
    //   std::make_shared<rm::Predictor<QUEUE_LENGTH, DW>>();

    const std::string fanblade_sub_topic_name_ = "/rune/transform/odom/fanblade";
    const std::string target_pub_topic_name_ = "/rune/target";
    const std::string allow_shoot_pub_name_ = "/rune/allow_shoot";
    const std::string pre_ready_pub_name_    = "/rune/pre_ready";     
    const std::string angle_debug_pub_topic_name_ = "/rune/debug/angle";
    const std::string omega_debug_pub_topic_name_ = "/rune/debug/omega";
    const std::string pre_x_debug_pub_name_ = "/rune/debug/pre_x";
    const std::string pre_y_debug_pub_name_ = "/rune/debug/pre_y";
    const std::string pre_z_debug_pub_name_ = "/rune/debug/pre_z";

    rclcpp::TimerBase::SharedPtr params_timer_ {nullptr};
    rclcpp::TimerBase::SharedPtr status_timer_{nullptr};

    rclcpp::Subscription<rune_sys_interfaces::msg::Fanblade>::SharedPtr sub_fanblade_{nullptr};
    rclcpp::Subscription<autoaim_sys_interfaces::msg::TrackedRune>::SharedPtr sub_tracked_rune_;
    rclcpp::Publisher<rune_sys_interfaces::msg::Target>::SharedPtr pub_target_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_pre_ready_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_allow_shoot_{nullptr};

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_angle_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_omega_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_pre_x_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_pre_y_{nullptr};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_debug_pre_z_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> pre_angle_pub_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> now_angle_pub_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> odom_fanblade_x_pub_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> odom_fanblade_y_pub_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> odom_fanblade_z_pub_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> odom_R_x_pub_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> odom_R_y_pub_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> odom_R_z_pub_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> n_vec_x_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> n_vec_y_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> n_vec_z_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> plane_vec_x_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> plane_vec_y_{nullptr};
    std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64>> plane_vec_z_{nullptr};

    /**
     * @brief 判断是否发弹
     */
    void checkShoot() {
      if(last_fanblade_id_ == -1) {
        last_fanblade_id_  = fanblade_id_;
        last_switch_time_  = now_time_ - begin_time_;
        shoot_delay_time_  = bullet_fly_time_ + 0.3;
        is_switch_         = true;
        return;
      }

      // RCLCPP_INFO(this->get_logger(), "last_fanblade_id: %d, now_fanblade_id: %d", last_fanblade_id_, fanblade_id_);
      double now_time = now_time_ - begin_time_;

      if(last_fanblade_id_ != fanblade_id_) {
        last_switch_time_ = now_time;
        last_shoot_time_  = now_time;
        last_fanblade_id_ = fanblade_id_;
        is_switch_ = true;
      }

      if(is_switch_) {
        double during_switch_time = now_time - last_switch_time_;
        if(during_switch_time > 0.4) {
          RCLCPP_INFO(this->get_logger(), "switch shoot! last_fanblade_id: %d, now_fanblade_id: %d, last_time: %d, now_time: %d", last_fanblade_id_, fanblade_id_);
          is_switch_ = false;
          last_switch_time_ = now_time;
          last_shoot_time_  = now_time;
          shoot_delay_time_  = bullet_fly_time_ + 0.5;
          allow_shoot_ = true;
        }
        return;
      }

      double during_shoot_time = now_time - last_shoot_time_;
      if(during_shoot_time > shoot_delay_time_) {
        RCLCPP_INFO(this->get_logger(), "shoot! last_time: %d, now_time: %d", last_shoot_time_, now_time);
        shoot_delay_time_ = bullet_fly_time_ + 0.5;
        last_shoot_time_ = now_time;
        allow_shoot_ = true;
        return;
      }

      allow_shoot_ = false;
    }

    /**
     * @brief The fan blade pose is inferred from the predicted Angle
     * 
     * @param target_pose target pose
     * @param angle Prediction Angle increment
     */

    void inferencePose(cv::Point3f & target_pose,const double dif_angle);
    /**
     * @brief The pose in the given coordinate system is transformed to the odom coordinate system
     * 
     * @param ori_pose Original pose
     * @param target_pose Target pose
     * @param ori_frame Original coordinate system
     * @param stamp timestamp
     */
    void FrameTransform2Odom(
      const cv::Point3d & ori_pose, cv::Point3d & target_pose, const std::string_view ori_frame,
      const rclcpp::Time & stamp);

    void reset()
    {
      last_fanblade_id_ = -1;
      buffer_count_ = 0;
      jump_transformation_count_ = 0;
      pre_init_ = false;
      pre_ready_ = false;
      angle_sequence_->clear();
      time_sequence_->clear();

      predictor_ceres_->reset();
    }

    /**
     * @brief 获取上三个角度的中间值
     */
    double getMiddleAngle() {
      double middle_angle = 0.0;
      std::sort(last_angles_.begin(), last_angles_.end());
      middle_angle = last_angles_[1];
      return middle_angle;
    }

    /**
     * @brief 检查角度是否跳变,记录跳变次数
     */
    // void checkAngle() {
    //   if(std::abs(angle_ - last_angle_) > 5) {
    //     RCLCPP_INFO(this->get_logger(), "check angle , last_angle: %f, angle_: %f", last_angle_, angle_);
    //     jump_transformation_count_++;
    //   }
    // }

    /**
     * @brief 处理数据，剔除异常值
     */
    void gengerateDelDataIds() {
      for (int i = 0; i < BUFFER_LENGTH; i++) {
        if(i == 0) {
          last_fanblade_id_ = 0;
          last_angle_ = angle_buffer_->at(i);
        }

        double angle_diff;
        if (rune_rotation_statue_ == RuneRotationStatue::CW) {
          angle_diff = last_angle_ - angle_buffer_->at(i);
        }
        else if (rune_rotation_statue_ == RuneRotationStatue::CCW) {
          angle_diff = angle_buffer_->at(i) - last_angle_;
        }
        double angle_diff_abs = std::abs(angle_diff);
        normalizeAngle(angle_diff_abs);

        if (angle_diff_abs < 0.01){
          if (!delete_ids_.empty() && delete_ids_.back() != i) {
                delete_ids_.push_back(last_fanblade_id_);
                delete_ids_.push_back(i);
            }
          delete_ids_.push_back(i);
        }
        last_fanblade_id_ = i;
      }
    }

    /**
     * @brief 
     */
    void cleanBuffer() {
      RCLCPP_INFO(this->get_logger(), "cleanBuffer");
      gengerateDelDataIds();
      RCLCPP_INFO(this->get_logger(), "delete_ids_ size: %d", delete_ids_.size());
      int del_id = delete_ids_.front();
      for (int i = 0; i < BUFFER_LENGTH; i++) {
        if(i == del_id) {
          RCLCPP_INFO(this->get_logger(), "delete_id: %d", i);
          delete_ids_.pop_front();
          angle_buffer_->erase(angle_buffer_->begin() + i);
          time_buffer_->erase(time_buffer_->begin() + i);
          del_id = delete_ids_.front();
        }
      }
      RCLCPP_INFO(this->get_logger(), "cleanBuffer end, delete_ids_ size: %d", delete_ids_.size());
    }

    /**
     * @brief 使角度在[0, 2pi]范围内
     */
    void  normalizeAngle(double & angle) {
      angle = std::fmod(angle, 2 * M_PI);
      if (angle < 0) {
        angle += 2 * M_PI;
      }
    }
    
    /**
     * @brief record data
     * 
     * @param out_file output file 
     * @param data1 data-1
     * @param data2 data-2
     */
    void recordData(
      const std::string_view out_file_path, const std::vector<double> & data1,
      const std::vector<double> & data2)
    {
      std::ofstream out_file(out_file_path.data(), std::ios::out);
      if (!out_file.good())
      {
        RCLCPP_ERROR(rclcpp::get_logger("prediction_node"), "Failed to write data: %s", out_file_path.data());
        return;
      }
      for (int i = 0; i < data1.size(); i++)
      {
        out_file << data1[i] << "," << data2[i] << std::endl;
      }
      out_file.close();
    }
  };
};
  // namespace rune

#endif  // PREDICTION_NODE_HPP_
