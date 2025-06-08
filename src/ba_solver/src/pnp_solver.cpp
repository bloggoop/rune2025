#include "ba_solver/pnp_solver.hpp"
#include <g2o/core/robust_kernel.h>
#include <g2o/core/robust_kernel_factory.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/types/slam3d/types_slam3d.h>
#include <opencv2/calib3d.hpp>
#include <Eigen/Core>
#include <opencv2/core/eigen.hpp>
#include <sophus/se3.hpp>
#include "rclcpp/rclcpp.hpp"
#include <sophus/so3.hpp>
#include "ba_solver/graph_optimizer.hpp"
namespace rm
{  
  constexpr double FIFTTEN_DEGREE_RAD = 15 * CV_PI / 180;
  PnPSolver::PnPSolver()
  {
    // Optimization information
    optimizer_.setVerbose(false);
    // Optimization method
    optimizer_.setAlgorithm(
      g2o::OptimizationAlgorithmFactory::instance()->construct(
          "lm_dense", solver_property_));
    lm_algorithm_ = dynamic_cast<g2o::OptimizationAlgorithmLevenberg *>(
    const_cast<g2o::OptimizationAlgorithm *>(optimizer_.algorithm()));
    lm_algorithm_->setUserLambdaInit(0.1);
  }
  double PnPSolver::calculateReprojectionError(const std::vector<cv::Point3f> &obj_pts,
                              const std::vector<cv::Point2f> &img_pts,
                              const cv::Mat &rvec,
                              const cv::Mat &tvec,
                              const cv::Mat  &camera_matrix,
                              const std::vector<double> &dist_coeffs,
                              const std::string &coord_frame_name) const noexcept
  {
    std::vector<cv::Point2f> reprojected_points;
    cv::projectPoints(
    obj_pts, rvec, tvec, camera_matrix, dist_coeffs, reprojected_points);
    double error = 0;
    for (size_t i = 0; i < img_pts.size(); ++i) 
    {
      error += cv::norm(img_pts[i] - reprojected_points[i]);
    }
    return error;
  }   
  Eigen::Matrix3d  PnPSolver::solveBa(const autoaim_sys_interfaces::msg::Armor &camera_armor, 
                                      const Eigen::Vector3d &t_camera_odom,
                                      const Eigen::Matrix3d &R_camera_odom,
                                      const Eigen::Matrix3d &R_odom_camera,
                                      const std::vector<cv::Point3f> &obj_pts,
                                      const std::vector<cv::Point2f> &img_pts,
                                      const Eigen::Matrix3d K) noexcept 
  {
    // Reset optimizer
    optimizer_.clear();

    Eigen::Matrix3d R_imu_armor = R_odom_camera * R_camera_odom;
    Sophus::SO3d R_camera_imu = Sophus::SO3d(R_odom_camera.transpose());

    // Compute the initial yaw from rotation matrix
    double initial_armor_yaw;
    auto theta_by_sin = std::asin(-R_imu_armor(0, 1));
    auto theta_by_cos = std::acos(R_imu_armor(1, 1));
    if (std::abs(theta_by_sin) > 1e-5) 
    {
      initial_armor_yaw = theta_by_sin > 0 ? theta_by_cos : -theta_by_cos;
    } 
    else 
    {
      initial_armor_yaw = R_imu_armor(1, 1) > 0 ? 0 : CV_PI;
    } 
    double armor_pitch = camera_armor.label == "Outpost" ? -FIFTTEN_DEGREE_RAD : FIFTTEN_DEGREE_RAD;
    Sophus::SO3d R_pitch = Sophus::SO3d::exp(Eigen::Vector3d(0, armor_pitch, 0));
    
    size_t id_counter = 0;
    
    VertexYaw *v_yaw = new VertexYaw();
    v_yaw->setId(id_counter++);
    v_yaw->setEstimate(initial_armor_yaw);
    optimizer_.addVertex(v_yaw);
  
    for (size_t i = 0; i < img_pts.size(); i++)
    { 
      g2o::VertexPointXYZ *v_point = new g2o::VertexPointXYZ();
      v_point->setId(id_counter++);
      v_point->setEstimate(Eigen::Vector3d(
        obj_pts[i].x, obj_pts[i].y, obj_pts[i].z));
      v_point->setFixed(true);
      optimizer_.addVertex(v_point); 

      EdgeProjection *edge = new EdgeProjection(R_camera_imu, R_pitch, t_camera_odom, K);
      edge->setId(id_counter++);
      edge->setVertex(0, v_yaw);
      edge->setVertex(1, v_point);
      edge->setMeasurement(Eigen::Vector2d(img_pts[i].x, img_pts[i].y));
      edge->setInformation(EdgeProjection::InfoMatrixType::Identity());
      edge->setRobustKernel(new g2o::RobustKernelHuber);
      optimizer_.addEdge(edge);
    }
  
    // Start optimizing
    optimizer_.initializeOptimization();
    optimizer_.optimize(20);

    // Get yaw angle after optimization
    double yaw_optimized = v_yaw->estimate();
    
    if (std::isnan(yaw_optimized)) 
    {
      std::cerr << "[PnPSolver] Yaw angle is nan after optimization" << std::endl;
      return R_imu_armor;
    }
    Sophus::SO3d R_yaw = Sophus::SO3d::exp(Eigen::Vector3d(0, 0, yaw_optimized));
    return (R_camera_imu * R_yaw * R_pitch).matrix();
  
  
  
  
  }
}
