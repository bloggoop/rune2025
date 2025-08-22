#include <iostream>
#include <Eigen/Dense>
#include <tuple>
#include <memory>
#include <queue>
namespace rune{
  struct RuneState {
    float angle;
    float time;
    Eigen::Vector3f target_center;
  };

  class RuneOdomSolver {
    private:
    int num_datas_;

    struct Plane {
        Eigen::Vector3f plane_point_;
        Eigen::Vector3f normal_vector_;
        Eigen::Vector3f plane_basic_vector_; //*作为平面上解算角度的基准向量
        float plane_params[4];

        Plane() = default;
        ~Plane() = default;
      };

      Eigen::Vector3f R_center_;
      Eigen::Vector3f plane_R_center_;
      Eigen::Vector3f odom_z_vector_ = {0, 0, 1};
      bool is_plane_solved_ = false;
      
      std::unique_ptr<Plane> plane_ = std::make_unique<Plane>();

    public:
      std::queue<Eigen::Vector3f> target_points_buffer_;
      RuneOdomSolver(int num_datas);
      ~RuneOdomSolver() = default;

      /**
       * @brief 使用该向量在平面上的投影作为基准向量
       */
      void updatePlane(Eigen::Vector3f basic_vector, Eigen::Vector3f normal_vector, Eigen::Vector3f plane_point);

      Eigen::Vector3f point2plane(Eigen::Vector3f point);

      float solveAngle(Eigen::Vector3f vec_);

      Eigen::Vector3f Rodrigues(Eigen::Vector3f vec_, float angle_, Eigen::Vector3f normal_vector_);
  };

}
