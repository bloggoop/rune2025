
#ifndef ARMOR_DETECTOR_GRAPH_OPTIMIZER_HPP_
#define ARMOR_DETECTOR_GRAPH_OPTIMIZER_HPP_
// g2o
#include <g2o/core/base_binary_edge.h>
#include <g2o/core/base_vertex.h>
// Eigen
#include <Eigen/Dense>
// Sophus
#include <sophus/so3.hpp>
#include <Eigen/Core>
#include <opencv2/core.hpp>
// g2o
#include <g2o/types/slam3d/vertex_pointxyz.h>
#include <g2o/core/auto_differentiation.h>
#include <g2o/core/base_binary_edge.h>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/base_vertex.h>
#include <g2o/core/optimization_algorithm.h>
#include <g2o/core/optimization_algorithm_factory.h>
#include <g2o/core/sparse_optimizer.h>
#include "ba_solver/ulits.hpp"

namespace rm {
// Vertex of graph optimization algorithm for the yaw angle
class VertexYaw : public g2o::BaseVertex<1, double> 
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  VertexYaw() = default;
  virtual void setToOriginImpl() override { _estimate = 0; }
  virtual void oplusImpl(const double *update) override;

  virtual bool read([[maybe_unused]] std::istream &in) override { return true; }
  virtual bool write([[maybe_unused]] std::ostream &out) const override { return true; }
};

// Edge of graph optimization algorithm for reporjection error calculation using
// yaw angle and observation
class EdgeProjection : public g2o::BaseBinaryEdge<2, Eigen::Vector2d, VertexYaw,
                                                  g2o::VertexPointXYZ> 
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  using InfoMatrixType = Eigen::Matrix<double, 2, 2>;

  EdgeProjection(const Sophus::SO3d &R_odom_camera, const Sophus::SO3d &R_pitch,
                 const Eigen::Vector3d &t, const Eigen::Matrix3d &K);
  virtual void computeError() override;

  virtual bool read([[maybe_unused]] std::istream &in) override { return true; }
  virtual bool write([[maybe_unused]] std::ostream &out) const override { return true; }

private:
  Sophus::SO3d R_odom_camera_;
  Sophus::SO3d R_pitch_;
  Eigen::Vector3d t_;
  Eigen::Matrix3d K_;
};

} // namespace rm
#endif // 
