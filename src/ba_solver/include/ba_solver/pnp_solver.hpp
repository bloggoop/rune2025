#ifndef BA_SOLVER_PNP_SOLVER_HPP_
#define BA_SOLVER_PNP_SOLVER_HPP_

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <unordered_map>
#include <vector>
#include <array>
#include <cstddef>
#include <tuple>
#include <vector>
#include "autoaim_sys_interfaces/msg/armor.hpp"
#include <sensor_msgs/msg/camera_info.hpp>
// 3rd party
#include <Eigen/Core>
#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <sophus/so3.hpp>
#include <std_msgs/msg/float32.hpp>
// g2o
#include <g2o/core/base_multi_edge.h>
#include <g2o/core/base_vertex.h>
#include <g2o/core/optimization_algorithm.h>
#include <g2o/core/optimization_algorithm_factory.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel.h>
#include <g2o/core/sparse_optimizer.h>
namespace rm
{
class PnPSolver 
{
public:
   PnPSolver();
   ~PnPSolver() = default;
   double calculateReprojectionError(const std::vector<cv::Point3f> &obj_pts,
                                    const std::vector<cv::Point2f> &img_pts,
                                    const cv::Mat &rvec,
                                    const cv::Mat &tvec,
                                    const cv::Mat  &camera_matrix,
                                    const std::vector<double> &dist_coeffs,
                                    const std::string &coord_frame_name) const noexcept;
    // Solve the armor pose using the BA algorithm, return the optimized rotation
   Eigen::Matrix3d solveBa(const autoaim_sys_interfaces::msg::Armor &camera_armor, 
                                    const Eigen::Vector3d &t_camera_odom,
                                    const Eigen::Matrix3d &R_camera_odom,
                                    const Eigen::Matrix3d &R_odom_camera,
                                    const std::vector<cv::Point3f> &obj_pts,
                                    const std::vector<cv::Point2f> &img_pts,
                                    const Eigen::Matrix3d K) noexcept;
   private:
   g2o::SparseOptimizer optimizer_;
   g2o::OptimizationAlgorithmProperty solver_property_;
   g2o::OptimizationAlgorithmLevenberg *lm_algorithm_;
};
}
#endif