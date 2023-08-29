
#include "recognition_package/SolvePose.hpp"

namespace rm
{
    SolvePose::SolvePose(const cv::Mat& _camera_matrix, const cv::Mat &_distortion_coeff) : camera_matrix(_camera_matrix),
                                                                                            dist_coeffs(_distortion_coeff)
    {

    }

    SolvePose::SolvePose(const std::array<double, 9> &_camera_matrix, const std::vector<double> &_distortion_coeff) : camera_matrix(cv::Mat(_camera_matrix)),
                                                                                                                      dist_coeffs(_distortion_coeff)
                         
    {

    }

    SolvePose::~SolvePose()
    {

    }

    int SolvePose::solvePnP(const std::array<cv::Point3f, 4> &object_points, const std::array<cv::Point2f, 4> &image_points, cv::Mat &t_vec, cv::Mat &r_vec)
    {
        return cv::solvePnP(object_points, image_points, camera_matrix, dist_coeffs, r_vec, t_vec, false, cv::SOLVEPNP_IPPE);
    }
}