
#include "ba_solver/graph_optimizer.hpp"
#include <algorithm>
#include <sophus/so3.hpp>
#include "ba_solver/ulits.hpp"
#include <g2o/solvers/dense/linear_solver_dense.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>
#include <sophus/so3.hpp>

namespace rm {

void VertexYaw::oplusImpl(const double *update) 
{
  Sophus::SO3d R_yaw = Sophus::SO3d::exp(Eigen::Vector3d(0, 0, update[0])) *
                       Sophus::SO3d::exp(Eigen::Vector3d(0, 0, _estimate));
  _estimate = R_yaw.log()(2);
}

EdgeProjection::EdgeProjection(const Sophus::SO3d &R_odom_camera,
                               const Sophus::SO3d &R_pitch,
                               const Eigen::Vector3d &t,
                               const Eigen::Matrix3d &K)
    : R_odom_camera_(R_odom_camera), R_pitch_(R_pitch), t_(t), K_(K) {}

void EdgeProjection::computeError() 
{
  // Get the rotation
  cv::Mat  r_imu_camrea_again,R_opencv,r_imu_camrea_again_rep;
  const cv::Mat REP103_2_OpenCV = (cv::Mat_<double>(3, 3) << 
    0, -1,  0,
    0,  0, -1,
    1,  0,  0);//用于重投影
  double yaw = static_cast<VertexYaw *>(_vertices[0])->estimate();
  Sophus::SO3d R_yaw = Sophus::SO3d::exp(Eigen::Vector3d(0, 0, yaw));
  Sophus::SO3d R = R_odom_camera_ * R_yaw * R_pitch_;
  Eigen::Matrix3d rotation_matrix = R.matrix();  //将李代数转换成旋转矩阵
  cv::Mat R_imu_camrea_again = utils::eigenToCv(rotation_matrix);//将旋转矩阵转换成cv::Mat
  cv::Rodrigues(R_imu_camrea_again,r_imu_camrea_again);//将旋转矩阵转换成旋转向量
  r_imu_camrea_again_rep = REP103_2_OpenCV * r_imu_camrea_again; //将旋转向量转换成opencv的旋转向量
  cv::Rodrigues(r_imu_camrea_again_rep,R_opencv);  //将opencv的旋转向量转换成旋转矩阵
  Eigen::Matrix3d eigen_OpenCV =utils::cvToEigen(R_opencv);
  Sophus::SO3d R_so3_opencv_vec = Sophus::SO3d(eigen_OpenCV);

  // Get the 3D point
  Eigen::Vector3d p_3d =
      static_cast<g2o::VertexPointXYZ *>(_vertices[1])->estimate();

  // Get the observed 2D point
  Eigen::Vector2d obs(_measurement);

  // Project the 3D point to the 2D point
  Eigen::Vector3d p_2d = R_so3_opencv_vec * p_3d + t_;
  p_2d = K_ * (p_2d / p_2d.z());

  // Calculate the error
  _error = obs - p_2d.head<2>();
}

} // namespace rm
