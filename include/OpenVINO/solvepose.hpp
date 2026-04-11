#pragma once
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <opencv2/opencv.hpp>

#include <array>
#include <string>

#include "OpenVINO/OpenVINO_rune.hpp"

namespace rune
{
  using Box = std::array<int, 4> ;
  // inline std::array<cv::Point3f, NUM_KEYPOINTS_out> world_points_list_out = 
  // {
  //   cv::Point3f(0, 0, 0),
  //   cv::Point3f(-159.412, -156.042, 12.5),
  //   cv::Point3f(159.412, -156.042, 12.5),
  //   cv::Point3f(185.777, 160.536, 12.5),
  //   cv::Point3f(-185.777, 160.536, 12.5),
  //   cv::Point3f(-176.047, -37.866, 8.5),
  //   cv::Point3f(176.047, -37.866, 8.5),
  //   cv::Point3f(178.681, 27.757, 8.5),
  //   cv::Point3f(-178.681, 27.757, 8.5),
  //   cv::Point3f(197.354, 368.526, 12.5),
  //   cv::Point3f(-197.354, 368.526, 12.5),
  //   cv::Point3f(69.508, -544.228, 12.5)
  // };

  // inline std::array<cv::Point3f, NUM_KEYPOINTS_target> world_points_list_target = 
  // {
  //   cv::Point3f(0,0,0),
  //   cv::Point3f( 0.0, -50.0, 0.0),
  //   cv::Point3f(-50.0, 0.0,  0.0),
  //   cv::Point3f( 0.0, 50.0,  0.0),
  //   cv::Point3f( 50.0, 0.0,  0.0),
  //   cv::Point3f(16.452, -133.99,0),
  //   cv::Point3f(-133.99, -16.452,0),
  //   cv::Point3f(-16.452, 133.99,0),
  //   cv::Point3f(133.99, 16.452,0)
  // };

  inline std::array<cv::Point3f, NUM_KEYPOINTS> world_points_list_fanblade = 
  { 
    // cv::Point3f(197.354, 368.526, 12.5),
    cv::Point3f(185.777, 160.536, 0),
    cv::Point3f(159.412, -156.042, 0),
    cv::Point3f(-159.412, -156.042, 0),
    cv::Point3f(-185.777, 160.536, 0),
    // cv::Point3f(-197.354, 368.526, 12.5),//先默认小符，后面要大改
  };


class SolvePose
{
private:
  cv::Mat camera_matrix_ = cv::Mat::ones(3, 3, CV_64FC1);
  std::vector<double> dist_coeffs_{};

  Box box_1 = {1, 2, 3, 4};
  Box box_2 = {5, 6, 7, 8};
  std::array<Box, 2> boxs = {box_1, box_2};

  cv::Mat r_vec_;
  cv::Mat t_vec_;

public:
  SolvePose()  = default;
  ~SolvePose() = default;

  SolvePose(const std::string config_filename);
  SolvePose(const cv::Mat & camera_matrix, const std::vector<double> & dist_coeffs);
  SolvePose(const std::array<double, 9> & camera_matrix, const std::vector<double> & dist_coeffs);

  void update(const cv::Mat & camera_matrix, const std::vector<double> & dist_coeffs);
  
  int jugle_points(std::vector<cv::Point3f> result);

  void solvePnP(const std::array<cv::Point3f, NUM_KEYPOINTS> & object_points,
                const std::array<cv::Point2f, NUM_KEYPOINTS> & image_points,
                cv::Mat & r_vec_,
                cv::Mat & t_vec_, cv::Mat& img_rec);
};
}  // namespace rune