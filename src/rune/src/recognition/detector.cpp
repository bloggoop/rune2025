/**
 * @file fan_blade.cpp
 * @author Bin Li (lybin1336258176@outlook.com)
 * @brief
 * @date 2023-10-10
 * @version 0.1
 *
 * @copyright Copyright (c) 2023 by Bin Li
 *
 */

// clang-format off
#include <cmath>
#include <stdexcept>
#include "recognition/recognition_node.hpp"
// clang-format on

namespace rune
{

#if CompetitionMode

void RecognitionNode::Preprocess(const std::shared_ptr<cv::Mat> & img)
{
  if (img->empty())
  {
    throw std::runtime_error("The image is empty !");
  }
  if (img->type() != CV_8UC3)
  {
    throw std::runtime_error("The image is not CV_8UC3 !");
  }
  cv::split(*img, *image_channels_);
  cv::cvtColor(*img, *img_bin_, cv::COLOR_RGB2GRAY);
  cv::threshold(*img_bin_,
                *img_bin_,
                (rune_color_ == LightColor::RED ? rune_params_->BinartThres_Red
                                                : rune_params_->BinaryThres_Blue),
                255,
                cv::THRESH_BINARY);
}

void RecognitionNode::Separate(const std::shared_ptr<cv::Mat> & img)
{
  if (img->empty())
  {
    throw std::runtime_error("The image is empty !");
  }
  if (img->type() != CV_8UC1)
  {
    throw std::runtime_error("The image is not CV_8UC1 !");
  }

  cv::Mat structuring_element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
  cv::morphologyEx(*img, *img, cv::MORPH_OPEN, structuring_element, cv::Point(-1, -1), 1);
  cv::morphologyEx(*img, *img, cv::MORPH_CLOSE, structuring_element, cv::Point(-1, -1), 1);
}

void RecognitionNode::FindContours(const std::shared_ptr<cv::Mat> & img)
{
  if (img->empty())
  {
    throw std::runtime_error("The image is empty !");
  }
  if (img->type() != CV_8UC1)
  {
    throw std::runtime_error("The image is not CV_8UC1 !");
  }
  if (!contours_->empty())
  {
    contours_->clear();
  }
  if (!hierarchy_->empty())
  {
    hierarchy_->clear();
  }

  cv::findContours(*img, *contours_, *hierarchy_, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  if (debug_ && debug_params_->con_img_)
  {
    cv::drawContours(*img_con_, *contours_, -1, cv::Scalar(201, 207, 54), 2);
  }
}

bool RecognitionNode::FindR()
{
  if (contours_->empty())
  {
    // RCLCPP_WARN(this->get_logger(), "Contours are empty!");
    return false;
  }
  if (hierarchy_->empty())
  {
    // RCLCPP_WARN(this->get_logger(), "Hierarchies are empty!");
    return false;
  }

  R_->clear();

  for (size_t i = 0; i < contours_->size(); i++)
  {
    R r_tem;

    /* 寻找没有父轮廓和子轮廓的轮廓 */
    if ((*hierarchy_)[i][3] != -1 || (*hierarchy_)[i][2] != -1)
    {
      continue;
    }

    /* 面积排除噪声 */
    double area = cv::contourArea((*contours_)[i]);
    if (area < rune_params_->RMinArea || area > rune_params_->RMaxArea)
    {
      continue;
    }

    /* 外接矩形宽高比排除噪声 */
    r_tem.R_Rect_       = cv::boundingRect((*contours_)[i]);
    r_tem.aspect_ratio_ = static_cast<double>(std::min(r_tem.R_Rect_.width, r_tem.R_Rect_.height)) /
      static_cast<double>(std::max(r_tem.R_Rect_.width, r_tem.R_Rect_.height));
    if (r_tem.aspect_ratio_ < rune_params_->RMinAspectRatio ||
        r_tem.aspect_ratio_ > rune_params_->RMaxAspectRatio)
    {
      continue;
    }

    /* 填充率排除噪声 */
    std::vector<cv::Point> hull;
    cv::convexHull(contours_->at(i), hull);
    const double hull_area = cv::contourArea(hull);
    const double rof = area / hull_area;
    if (rof < rune_params_->RMinROF || rof > rune_params_->RMaxROF || !std::isnormal(rof))
    {
      continue;
    }

    /* 寻找R型圆框 */
    cv::minEnclosingCircle((*contours_)[i], r_tem.center_, r_tem.radius_);

    R_->emplace_back(r_tem);
  }

  if (debug_ && debug_params_->rec_img_)
  {
    for (const auto & r : (*R_))
    {
      cv::circle(*img_rec_, r.center_, r.radius_, cv::Scalar(26, 196, 82), 2);
      cv::circle(*img_rec_, r.center_, 3, cv::Scalar(0, 255, 0), -1);
      cv::putText(*img_rec_,
                  "(" + std::to_string(static_cast<int>(r.center_.x)) + "," +
                    std::to_string(static_cast<int>(r.center_.y)) + ")",
                  r.center_ + cv::Point2f(-20, -20),
                  cv::FONT_HERSHEY_TRIPLEX,
                  0.5,
                  cv::Scalar(255, 0, 255));
    }
  }

  if (R_->empty())
  {
    return false;
  } else
  {
    return true;
  }
}

void RecognitionNode::FindT()
{
  if (!finded_R_)
  {
    return;
  }

  Ts_->clear();

  for (size_t i = 0; i < contours_->size(); i++)
  {
    T t_tem;

    /* 寻找没有父轮廓和子轮廓的轮廓 */
    if ((*hierarchy_)[i][3] != -1 || (*hierarchy_)[i][2] != -1)
    {
      continue;
    }

    /* 面积排除噪声 */
    double area = cv::contourArea((*contours_)[i]);
    if (area < rune_params_->TMinArea || area > rune_params_->TMaxArea)
    {
      continue;
    }

    /* 外接矩形宽高比排除噪声 */
    t_tem.rotated_rect_ = cv::minAreaRect((*contours_)[i]);
    t_tem.rotated_rect_.points(t_tem.points_.data());
    t_tem.center_       = t_tem.rotated_rect_.center;
    t_tem.aspect_ratio_ = static_cast<double>(std::min(t_tem.rotated_rect_.size.width,
                                                       t_tem.rotated_rect_.size.height)) /
      static_cast<double>(std::max(t_tem.rotated_rect_.size.width,
                                   t_tem.rotated_rect_.size.height));
    if (t_tem.aspect_ratio_ < rune_params_->TMinAspectRatio ||
        t_tem.aspect_ratio_ > rune_params_->TMaxAspectRatio)
    {
      continue;
    }

    /* 填充率排除噪声 */
    std::vector<cv::Point> hull;
    cv::convexHull(contours_->at(i), hull);
    const double hull_area = cv::contourArea(hull);
    const double t_tem_rof = area / hull_area;
    if (t_tem_rof < rune_params_->TMinROF || t_tem_rof > rune_params_->TMaxROF || !std::isnormal(t_tem_rof))
    {
      continue;
    }

    t_tem.rotated_rect_.points(t_tem.points_.data());
    Ts_->emplace_back(t_tem);
  }

  if (debug_ && debug_params_->rec_img_)
  {
    for (const auto & t : (*Ts_))
    {
      for (int i = 0; i < 4; i++)
      {
        cv::line(*img_rec_, t.points_[i], t.points_[(i + 1) % 4], cv::Scalar(26, 196, 82), 2);
        cv::circle(*img_rec_, t.points_[i], i + 1, cv::Scalar(0, 0, 255), 2);
      }
      cv::circle(*img_rec_, t.center_, 3, cv::Scalar(102, 245, 255), -1);
      // cv::putText(*img_rec_,
      //             "T",
      //             t.center_ + cv::Point2f(-20, -20),
      //             cv::FONT_HERSHEY_TRIPLEX,
      //             0.8,
      //             cv::Scalar(255, 0, 255));
    }
  }
}

// 飞行中的弹丸会影响Moon的识别（暂时无法处理）
void RecognitionNode::FindMoon()
{
  if (!finded_R_)
  {
    return;
  }

  moons_->clear();

  for (size_t i = 0; i < contours_->size(); i++)
  {
    Moon moon_tem;

    /* 寻找没有父轮廓和子轮廓的轮廓 */
    if ((*hierarchy_)[i][3] != -1 || (*hierarchy_)[i][2] != -1)
    {
      continue;
    }

    /* 面积排除噪声 */
    double area = cv::contourArea((*contours_)[i]);
    if (area < rune_params_->MoonMinArea || area > rune_params_->MoonMaxArea)
    {
      continue;
    }

    /* 外接矩形宽高比排除噪声 */
    moon_tem.rotated_rect_ = cv::minAreaRect((*contours_)[i]);
    moon_tem.rotated_rect_.points(moon_tem.points_.data());
    moon_tem.center_       = moon_tem.rotated_rect_.center;
    moon_tem.aspect_ratio_ = static_cast<double>(std::min(moon_tem.rotated_rect_.size.width,
                                                          moon_tem.rotated_rect_.size.height)) /
      static_cast<double>(std::max(moon_tem.rotated_rect_.size.width,
                                   moon_tem.rotated_rect_.size.height));
    if (moon_tem.aspect_ratio_ < rune_params_->MoonMinAspectRatio ||
        moon_tem.aspect_ratio_ > rune_params_->MoonMaxAspectRatio)
    {
      continue;
    }

    /* 填充率排除噪声 */
    std::vector<cv::Point> hull;
    cv::convexHull(contours_->at(i), hull);
    const double hull_area = cv::contourArea(hull);
    const double moon_tem_rof = area / hull_area;
    if (moon_tem_rof < rune_params_->MoonMinROF || moon_tem_rof > rune_params_->MoonMaxROF)
    {
      continue;
    }

    moons_->emplace_back(moon_tem);
  }

  if (debug_ && debug_params_->rec_img_)
  {
    for (const auto & moon : (*moons_))
    {
      for (int i = 0; i < 4; i++)
      {
        cv::line(*img_rec_, moon.points_[i], moon.points_[(i + 1) % 4], cv::Scalar(26, 196, 82), 2);
        cv::circle(*img_rec_, moon.points_[i], i + 1, cv::Scalar(0, 0, 255), 2);
      }
      cv::circle(*img_rec_, moon.center_, 3, cv::Scalar(102, 245, 255), -1);
      cv::putText(*img_rec_,
                  "Moon",
                  moon.center_ + cv::Point2f(-20, -20),
                  cv::FONT_HERSHEY_TRIPLEX,
                  0.8,
                  cv::Scalar(255, 0, 255));
    }
  }
}

bool RecognitionNode::FindFanBlade()
{
  if (!fanblade_.use_count())
  {
    fanblade_ = std::make_shared<FanBlade>();
  }

  if (!finded_R_ || Ts_->empty())
  {
    return false;
  }

  std::shared_ptr<std::vector<R>> waterfall_light_R = std::make_shared<std::vector<R>>();
  Moon matched_moon{};
  T matched_t{};
  int matched_r_count = 0;
  bool is_matched = false;

  for (auto & t1 : *Ts_)
  {
    for (auto & t2 : *Ts_)
    {
      if (t1.center_ == t2.center_ || is_matched)
      {
        continue;
      }

      for (const auto & r : *R_)
      {
        const double angle = getAngle(r.center_, t1.center_, t2.center_);
        if (std::abs(angle) < 2.0 / 180.0 * M_PI)
        {
          matched_r_count++;
          waterfall_light_R->emplace_back(r);
        }
        else
        {
          matched_r_count--;
        }

        if (matched_r_count >= R_->size() / 2.0 && matched_r_count >= rune_params_->MinWaterfallLightCount)
        {
          const R & waterfall_light_r = waterfall_light_R->at(0);
          const double dis1 = dist2D<cv::Point2d>(waterfall_light_r.center_, t1.center_);
          const double dis2 = dist2D<cv::Point2d>(waterfall_light_r.center_, t2.center_);
          if (dis1 < dis2)
          {
            matched_t = t1;
            matched_moon.center_ = t2.center_;
            matched_moon.points_ = t2.points_;
            matched_moon.rotated_rect_ = t2.rotated_rect_;
          }
          else
          {
            matched_t = t2;
            matched_moon.center_ = t1.center_;
            matched_moon.points_ = t1.points_;
            matched_moon.rotated_rect_ = t1.rotated_rect_;
          }
          is_matched = true;
        }
      }

      if (!is_matched)
      {
        matched_r_count = 0;
      }
    }
  }

  if (!is_matched)
  {
    return false;
  }

  // judge rune color
  int color_count = 0;
  for(const auto & r_tem : *waterfall_light_R)
  {
    bool is_my_rune = JudgeColor(*image_channels_, r_tem.R_Rect_) == rune_color_ ? true : false;
    if (is_my_rune)
    {
      color_count++;
    } else
    {
      color_count--;
    } 
  }
  if(color_count < waterfall_light_R->size() / 2.0 && !waterfall_light_R->empty())
  {
    RCLCPP_WARN(this->get_logger(), "dont match rune color!");
    return false;
  }

  std::array<cv::Point2d, 4> pnp_2D_points;
  for(const auto & point : matched_moon.points_)
  {
    cv::Vec2d vec_Moon2T {matched_t.center_.x - matched_moon.center_.x,
                          matched_t.center_.y - matched_moon.center_.y};
    cv::Vec2d vec_Moon2Point {point.x - matched_moon.center_.x,
                              point.y - matched_moon.center_.y};
    vec_Moon2T = cv::normalize(vec_Moon2T);
    vec_Moon2Point = cv::normalize(vec_Moon2Point);

    const double dot_val = vec_Moon2T.dot(vec_Moon2Point);
    if(dot_val < 0)
    {
      continue;
    }

    const double cross_product_val = crossProduct<cv::Point2d>(vec_Moon2T, vec_Moon2Point);
    if(cross_product_val > 0)
    {
      pnp_2D_points.at(0) = point;
    }
    else if(cross_product_val < 0)
    {
      pnp_2D_points.at(1) = point;
    }
    else
    {
      throw std::runtime_error("find pnp 2D points error");
    }
  }
  for(const auto & point : matched_t.points_)
  {
    cv::Vec2d vec_T2Moon {matched_moon.center_.x - matched_t.center_.x,
                          matched_moon.center_.y - matched_t.center_.y};
    cv::Vec2d vec_T2Point {point.x - matched_t.center_.x,
                              point.y - matched_t.center_.y};
    vec_T2Moon = cv::normalize(vec_T2Moon);
    vec_T2Point = cv::normalize(vec_T2Point);

    const double dot_val = vec_T2Moon.dot(vec_T2Point);
    if(dot_val < 0)
    {
      continue;
    }

    const double cross_product_val = crossProduct<cv::Point2d>(vec_T2Moon, vec_T2Point);
    if(cross_product_val > 0)
    {
      pnp_2D_points.at(2) = point;
    }
    else if(cross_product_val < 0)
    {
      pnp_2D_points.at(3) = point;
    }
    else
    {
      throw std::runtime_error("find pnp 2D points error");
    }
  }

  cv::Point2f center(matched_moon.center_.x * rune_params_->FanBladeCenter_Moon_T_1 +
                       matched_t.center_.x * rune_params_->FanBladeCenter_Moon_T_2,
                     matched_moon.center_.y * rune_params_->FanBladeCenter_Moon_T_1 +
                       matched_t.center_.y * rune_params_->FanBladeCenter_Moon_T_2);

  /* build fanblade */
  fanblade_->empty_      = false;
  fanblade_->time_stamp_ = this->now(); /**< init*/
  fanblade_->t_          = matched_t;
  fanblade_->moon_       = matched_moon;
  fanblade_->center_     = center;               /**< assignment*/
  fanblade_->center_3D_  = cv::Point3f(0, 0, 0); /**< init*/
  fanblade_->pnp_detection_points_3D_[0] =
    cv::Point3f(rune_params_->MoonWidth / 2, -rune_params_->FanbladeCenter2Moontop, 0);
  fanblade_->pnp_detection_points_3D_[1] =
    cv::Point3f(-rune_params_->MoonWidth / 2, -rune_params_->FanbladeCenter2Moontop, 0);
  fanblade_->pnp_detection_points_3D_[2] =
    cv::Point3f(-rune_params_->TWidth / 2, rune_params_->FanbladeCenter2Ttop, 0);
  fanblade_->pnp_detection_points_3D_[3] =
    cv::Point3f(rune_params_->TWidth / 2, rune_params_->FanbladeCenter2Ttop, 0);
  fanblade_->pnp_detection_points_2D_[0] = pnp_2D_points[0];
  fanblade_->pnp_detection_points_2D_[1] = pnp_2D_points[1];
  fanblade_->pnp_detection_points_2D_[2] = pnp_2D_points[2];
  fanblade_->pnp_detection_points_2D_[3] = pnp_2D_points[3];

  if (!last_fanblade_->empty_)
  {
    cv::Rect2f now_rect       = fanblade_->moon_.rotated_rect_.boundingRect2f();
    cv::Rect2f last_rect      = last_fanblade_->moon_.rotated_rect_.boundingRect2f();
    cv::Rect2f rect_and       = now_rect | last_rect; /**< 矩形并集*/
    cv::Rect2f rect_intersect = now_rect & last_rect; /**< 矩形交集*/
    double iou = static_cast<double>(rect_intersect.area()) / static_cast<double>(rect_and.area());
    if (iou > IOU_thre_)
    {
      fanblade_->fanblade_statue_ = FanbladeStatue::MATCHING;
      // RCLCPP_INFO(this->get_logger(), "now-fanblade matched last-fanblade, IOU: %lf", iou);
    } else
    {
      fanblade_->fanblade_statue_ = FanbladeStatue::NO_MATCHING;
      // RCLCPP_INFO(this->get_logger(), "now-fanblade dont match last-fanblade, IOU: %lf", iou);
    }
  } else
  {
    fanblade_->fanblade_statue_ = FanbladeStatue::NO_MATCHING;
  }

  if (debug_ && debug_params_->rec_img_)
  {
    // draw fanblade center
    cv::circle(*img_rec_, center, 5, cv::Scalar(150, 47, 235), -1);

    // draw matched moon and t
    for (int i = 0; i < 4; i++)
    {
      cv::line(*img_rec_, 
           matched_t.points_[i], 
           matched_t.points_[(i + 1) % 4],
           cv::Scalar(0, 97, 255),
           4);
      cv::circle(*img_rec_,
                 matched_t.points_[i],
                 i + 1,
                 cv::Scalar(0, 0, 255),
                 2);
      cv::line(*img_rec_, 
           matched_moon.points_[i], 
           matched_moon.points_[(i + 1) % 4],
           cv::Scalar(0, 97, 255),
           2);
      cv::circle(*img_rec_,
                 matched_moon.points_[i],
                 i + 1,
                 cv::Scalar(0, 0, 255),
                 4);
    }
    cv::circle(*img_rec_,
               matched_t.center_,
               3,
               cv::Scalar(102, 245, 255),
               -1);
    cv::putText(*img_rec_,
                "T",
                matched_t.center_ + cv::Point2f(-20, -20),
                cv::FONT_HERSHEY_TRIPLEX,
                0.8,
                cv::Scalar(255, 0, 255));
    cv::circle(*img_rec_,
               matched_moon.center_,
               3,
               cv::Scalar(102, 245, 255),
               -1);
    cv::putText(*img_rec_,
                "moon",
                matched_moon.center_ + cv::Point2f(-20, -20),
                cv::FONT_HERSHEY_TRIPLEX,
                0.8,
                cv::Scalar(255, 0, 255));
  }

  return true;
}

RecognitionNode::LightColor RecognitionNode::JudgeColor(const std::array<cv::Mat, 3> image_channels,
                                                        const cv::Rect2f & rect)
{
  const cv::Scalar scalar_red  = cv::mean(image_channels[2](rect));
  const cv::Scalar scalar_blue = cv::mean(image_channels[0](rect));

  return (scalar_red[0] > scalar_blue[0]) ? LightColor::RED : LightColor::BLUE;
}

double RecognitionNode::getAngle(const cv::Point2f & center,
                                 const cv::Point2f & p1,
                                 const cv::Point2f & p2)
{
  cv::Vec2d v1{p1.x - center.x, p1.y - center.y};
  cv::Vec2d v2{p2.x - center.x, p2.y - center.y};
  v1           = cv::normalize(v1);
  v2           = cv::normalize(v2);
  double angle = std::acos(v1.dot(v2));
  if (!std::isnormal(angle))
  {
    throw std::runtime_error("getAngle Error: angle isnt normal!");
  }
  return angle;
}

#else

void RecognitionNode::Preprocess(const std::shared_ptr<cv::Mat> & img)
{
  if (img->empty())
  {
    throw std::runtime_error("The image is empty !");
  }
  if (img->type() != CV_8UC3)
  {
    throw std::runtime_error("The image is not CV_8UC3 !");
  }
  cv::split(*img, *image_channels_);
  cv::cvtColor(*img, *img_bin_, cv::COLOR_RGB2GRAY);
  cv::threshold(*img_bin_,
                *img_bin_,
                (rune_color_ == LightColor::RED ? rune_params_->BinartThres_Red
                                                : rune_params_->BinaryThres_Blue),
                255,
                cv::THRESH_BINARY);
}

void RecognitionNode::Separate(const std::shared_ptr<cv::Mat> & img)
{
  if (img->empty())
  {
    throw std::runtime_error("The image is empty !");
  }
  if (img->type() != CV_8UC1)
  {
    throw std::runtime_error("The image is not CV_8UC1 !");
  }

  cv::Mat structuring_element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
  cv::morphologyEx(*img, *img, cv::MORPH_OPEN, structuring_element, cv::Point(-1, -1), 1);
}

void RecognitionNode::FindContours(const std::shared_ptr<cv::Mat> & img)
{
  if (img->empty())
  {
    throw std::runtime_error("The image is empty !");
  }
  if (img->type() != CV_8UC1)
  {
    throw std::runtime_error("The image is not CV_8UC1 !");
  }
  if (!contours_->empty())
  {
    contours_->clear();
  }
  if (!hierarchy_->empty())
  {
    hierarchy_->clear();
  }

  cv::findContours(*img, *contours_, *hierarchy_, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  if (debug_ && debug_params_->con_img_)
  {
    cv::drawContours(*img_con_, *contours_, -1, cv::Scalar(201, 207, 54), 1);
  }
}

//TODO: 增加填充度排除筛选到的多个R
bool RecognitionNode::FindR()
{
  if (contours_->empty())
  {
    // RCLCPP_WARN(this->get_logger(), "Contours are empty!");
    return false;
  }
  if (hierarchy_->empty())
  {
    // RCLCPP_WARN(this->get_logger(), "Hierarchies are empty!");
    return false;
  }

  R_->clear();

  for (size_t i = 0; i < contours_->size(); i++)
  {
    R r_tem;

    /* 寻找没有父轮廓和子轮廓的轮廓 */
    if ((*hierarchy_)[i][3] != -1 || (*hierarchy_)[i][2] != -1)
    {
      continue;
    }

    /* 面积排除噪声 */
    double area = cv::contourArea((*contours_)[i]);
    if (area < rune_params_->RMinArea || area > rune_params_->RMaxArea)
    {
      continue;
    }

    /* Hu矩模型匹配 */
    std::unique_ptr moment = std::make_unique<cv::Moments>(cv::moments((*contours_)[i], true));
    cv::Mat hu;
    cv::HuMoments(*moment, hu);
    bool flag = false;
    for (int j = 0; j < 7; j++)
    {
      if (hu.at<double>(j) < rune_params_->R_Hu_min[j] ||
          hu.at<double>(j) > rune_params_->R_Hu_max[j])
      {
        flag = true;
        break;
      }
    }
    if (flag)
    {
      continue;
    }

    /* 外接矩形宽高比排除噪声 */
    r_tem.R_Rect_       = cv::boundingRect((*contours_)[i]);
    r_tem.aspect_ratio_ = static_cast<double>(std::min(r_tem.R_Rect_.width, r_tem.R_Rect_.height)) /
      static_cast<double>(std::max(r_tem.R_Rect_.width, r_tem.R_Rect_.height));
    if (r_tem.aspect_ratio_ < rune_params_->RMinAspectRatio ||
        r_tem.aspect_ratio_ > rune_params_->RMaxAspectRatio)
    {
      continue;
    }

    /* 填充率排除噪声 */
    double rof = area / r_tem.R_Rect_.area();
    if (rof < rune_params_->RMinROF || rof > rune_params_->RMaxROF)
    {
      continue;
    }

    /* 寻找R型圆框 */
    cv::minEnclosingCircle((*contours_)[i], r_tem.center_, r_tem.radius_);

    bool is_my_rune = JudgeColor(*image_channels_, r_tem.R_Rect_) == rune_color_ ? true : false;
    if (!is_my_rune)
    {
      // RCLCPP_INFO(this->get_logger(),
      //             "This isnt my rune(%s), continue.",
      //             rune_color_ == LightColor::BLUE ? "Blue" : "Red");
      continue;
    }

    R_->emplace_back(r_tem);
  }

  //TODO: 排除查找到的多个R
  // if (R_->size() != 1)
  // {
  // }

  if (debug_ && debug_params_->rec_img_)
  {
    for (const auto & r : (*R_))
    {
      cv::circle(*img_rec_, r.center_, r.radius_, cv::Scalar(26, 196, 82), 2);
      cv::circle(*img_rec_, r.center_, 3, cv::Scalar(0, 255, 0), -1);
      cv::putText(*img_rec_,
                  "(" + std::to_string(static_cast<int>(r.center_.x)) + "," +
                    std::to_string(static_cast<int>(r.center_.y)) + ")",
                  r.center_ + cv::Point2f(-20, -20),
                  cv::FONT_HERSHEY_TRIPLEX,
                  0.5,
                  cv::Scalar(255, 0, 255));
    }
  }

  if (R_->empty())
  {
    return false;
  } else
  {
    return true;
  }
}

void RecognitionNode::FindT()
{
  if (!finded_R_)
  {
    return;
  }

  Ts_->clear();

  for (size_t i = 0; i < contours_->size(); i++)
  {
    T t_tem;

    /* 寻找没有父轮廓和子轮廓的轮廓 */
    if ((*hierarchy_)[i][3] != -1 || (*hierarchy_)[i][2] != -1)
    {
      continue;
    }

    /* 面积排除噪声 */
    double area = cv::contourArea((*contours_)[i]);
    if (area < rune_params_->TMinArea || area > rune_params_->TMaxArea)
    {
      continue;
    }

    /* Hu矩模型匹配 */
    std::unique_ptr moment = std::make_unique<cv::Moments>(cv::moments((*contours_)[i], true));
    cv::Mat hu;
    cv::HuMoments(*moment, hu);
    bool flag = false;
    for (int j = 0; j < 2; j++)
    {
      if (hu.at<double>(j) < rune_params_->T_Hu_min[j] ||
          hu.at<double>(j) > rune_params_->T_Hu_max[j])
      {
        flag = true;
        break;
      }
    }
    if (flag)
    {
      continue;
    }

    /* 外接矩形宽高比排除噪声 */
    t_tem.rotated_rect_ = cv::minAreaRect((*contours_)[i]);
    t_tem.rotated_rect_.points(t_tem.points_.data());
    t_tem.center_       = t_tem.rotated_rect_.center;
    t_tem.aspect_ratio_ = static_cast<double>(std::min(t_tem.rotated_rect_.size.width,
                                                       t_tem.rotated_rect_.size.height)) /
      static_cast<double>(std::max(t_tem.rotated_rect_.size.width,
                                   t_tem.rotated_rect_.size.height));
    if (t_tem.aspect_ratio_ < rune_params_->TMinAspectRatio ||
        t_tem.aspect_ratio_ > rune_params_->TMaxAspectRatio)
    {
      continue;
    }

    /* 填充率排除噪声 */
    double t_tem_rof = area / (t_tem.rotated_rect_.size.height * t_tem.rotated_rect_.size.width);
    if (t_tem_rof < rune_params_->TMinROF || t_tem_rof > rune_params_->TMaxROF)
    {
      continue;
    }

    t_tem.rotated_rect_.points(t_tem.points_.data());
    Ts_->emplace_back(t_tem);
  }

  if (Ts_->size() != 1)
  {
    // RCLCPP_WARN(this->get_logger(), "Find more than one T (skip to find the fanblade)");
  }

  if (debug_ && debug_params_->rec_img_)
  {
    for (const auto & t : (*Ts_))
    {
      for (int i = 0; i < 4; i++)
      {
        cv::line(*img_rec_, t.points_[i], t.points_[(i + 1) % 4], cv::Scalar(26, 196, 82), 2);
        cv::circle(*img_rec_, t.points_[i], i + 1, cv::Scalar(0, 0, 255), 2);
      }
      cv::circle(*img_rec_, t.center_, 3, cv::Scalar(102, 245, 255), -1);
    }
  }
}

// 飞行中的弹丸会影响Moon的识别（暂时无法处理）
void RecognitionNode::FindMoon()
{
  if (!finded_R_)
  {
    return;
  }

  moons_->clear();

  for (size_t i = 0; i < contours_->size(); i++)
  {
    Moon moon_tem;

    /* 寻找没有父轮廓和子轮廓的轮廓 */
    if ((*hierarchy_)[i][3] != -1 || (*hierarchy_)[i][2] != -1)
    {
      continue;
    }

    /* 面积排除噪声 */
    double area = cv::contourArea((*contours_)[i]);
    if (area < rune_params_->MoonMinArea || area > rune_params_->MoonMaxArea)
    {
      continue;
    }

    /* 外接矩形宽高比排除噪声 */
    moon_tem.rotated_rect_ = cv::minAreaRect((*contours_)[i]);
    moon_tem.rotated_rect_.points(moon_tem.points_.data());
    moon_tem.center_       = moon_tem.rotated_rect_.center;
    moon_tem.aspect_ratio_ = static_cast<double>(std::max(moon_tem.rotated_rect_.size.width,
                                                          moon_tem.rotated_rect_.size.height)) /
      static_cast<double>(std::min(moon_tem.rotated_rect_.size.width,
                                   moon_tem.rotated_rect_.size.height));
    if (moon_tem.aspect_ratio_ < rune_params_->MoonMinAspectRatio ||
        moon_tem.aspect_ratio_ > rune_params_->MoonMaxAspectRatio)
    {
      continue;
    }

    /* 填充率排除噪声 */
    double moon_tem_rof =
      area / (moon_tem.rotated_rect_.size.width * moon_tem.rotated_rect_.size.height);
    if (moon_tem_rof < rune_params_->MoonMinROF || moon_tem_rof > rune_params_->MoonMaxROF)
    {
      continue;
    }

    moons_->emplace_back(moon_tem);
  }

  if (debug_ && debug_params_->rec_img_)
  {
    for (const auto & moon : (*moons_))
    {
      for (int i = 0; i < 4; i++)
      {
        cv::line(*img_rec_, moon.points_[i], moon.points_[(i + 1) % 4], cv::Scalar(26, 196, 82), 2);
        cv::circle(*img_rec_, moon.points_[i], i + 1, cv::Scalar(0, 0, 255), 2);
      }
      cv::circle(*img_rec_, moon.center_, 3, cv::Scalar(102, 245, 255), -1);
    }
  }
}

bool RecognitionNode::FindFanBlade()
{
  fanblade_ = std::make_shared<FanBlade>();

  if (!finded_R_)
  {
    return false;
  }
  if (Ts_->size() != 1)
  {
    return false;
  }
  if (moons_->empty())
  {
    return false;
  }

  std::shared_ptr<std::vector<cv::Point2f>> centers = std::make_shared<std::vector<cv::Point2f>>();
  Moon matched_moon;
  for (auto & moon : *moons_)
  {
    /* 角度差排除Moon */
    if (std::abs(moon.rotated_rect_.angle - (*Ts_)[0].rotated_rect_.angle) > 5.0)
    {
      // RCLCPP_INFO(this->get_logger(),
      //             "Moon and T dif-angle: %f, continue. Moon-Angle: %f, T-Angle: %f",
      //             std::abs(moon.rotated_rect_.angle - (*Ts_)[0].rotated_rect_.angle),
      //             moon.rotated_rect_.angle,
      //             (*Ts_)[0].rotated_rect_.angle);
      continue;
    }

    moon.statue_ = Statue::MATCHING;
    matched_moon = moon;

    centers->emplace_back(moon.center_.x * rune_params_->FanBladeCenter_Moon_T_1 +
                            (*Ts_)[0].center_.x * rune_params_->FanBladeCenter_Moon_T_2,
                          moon.center_.y * rune_params_->FanBladeCenter_Moon_T_1 +
                            (*Ts_)[0].center_.y * rune_params_->FanBladeCenter_Moon_T_2);

    if (debug_ && debug_params_->rec_img_)
    {
      /* 绘制Moon和T中心的连线 */
      cv::line(*img_rec_, moon.center_, (*Ts_)[0].center_, cv::Scalar(45, 34, 245), 2);
    }
  }

  if (centers->empty())
  {
    return false;
  }

  /* 对于查找到的多个扇叶中心点，取距离R框中心最近的 */
  if (centers->size() != 1)
  {
    std::sort(centers->begin(), centers->end(), [&](cv::Point2f t1, cv::Point2f t2) {
      return dist2D(t1, (*R_)[0].center_) < dist2D(t2, (*R_)[0].center_) ? true : false;
    });
  }

  /* build fanblade */
  fanblade_->empty_      = false;
  fanblade_->time_stamp_ = this->now(); /**< init*/
  fanblade_->t_          = (*Ts_)[0];
  fanblade_->moon_       = matched_moon;
  fanblade_->center_     = (*centers)[0];        /**< assignment*/
  fanblade_->center_3D_  = cv::Point3f(0, 0, 0); /**< init*/
  fanblade_->pnp_detection_points_3D_[0] =
    cv::Point3f(0, -(rune_params_->FanbladeCenter2Moontop + rune_params_->MoonHeight / 2.0), 0);
  fanblade_->pnp_detection_points_3D_[1] =
    cv::Point3f(0,
                rune_params_->RuneRadius,
                rune_params_->RHeight);  //TODO:注意R型灯有高度，场地R标高度与官方不同
  fanblade_->pnp_detection_points_3D_[2] =
    cv::Point3f(rune_params_->MoonWidth / 2, -rune_params_->FanbladeCenter2Moontop, 0);
  fanblade_->pnp_detection_points_3D_[3] =
    cv::Point3f(-rune_params_->MoonWidth / 2, -rune_params_->FanbladeCenter2Moontop, 0);
  fanblade_->pnp_detection_points_2D_[0] = matched_moon.center_;
  fanblade_->pnp_detection_points_2D_[1] = (*R_)[0].center_;
  if (fanblade_->center_.x > (*R_)[0].center_.x && fanblade_->center_.y >= (*R_)[0].center_.y)
  {
    fanblade_->pnp_detection_points_2D_[2] = matched_moon.points_[1];
    fanblade_->pnp_detection_points_2D_[3] = matched_moon.points_[0];
  } else if (fanblade_->center_.x >= (*R_)[0].center_.x &&
             fanblade_->center_.y < (*R_)[0].center_.y)
  {
    fanblade_->pnp_detection_points_2D_[2] = matched_moon.points_[0];
    fanblade_->pnp_detection_points_2D_[3] = matched_moon.points_[3];
  } else if (fanblade_->center_.x < (*R_)[0].center_.x &&
             fanblade_->center_.y <= (*R_)[0].center_.y)
  {
    fanblade_->pnp_detection_points_2D_[2] = matched_moon.points_[3];
    fanblade_->pnp_detection_points_2D_[3] = matched_moon.points_[2];
  } else
  {
    fanblade_->pnp_detection_points_2D_[2] = matched_moon.points_[2];
    fanblade_->pnp_detection_points_2D_[3] = matched_moon.points_[1];
  }
  // fanblade_->pnp_detection_points_3D_[0] =
  //   cv::Point3f(rune_params_->MoonWidth / 2.0, -rune_params_->FanbladeCenter2Moontop, 0);
  // fanblade_->pnp_detection_points_3D_[1] =
  //   cv::Point3f(-rune_params_->MoonWidth / 2.0, -rune_params_->FanbladeCenter2Moontop, 0);
  // fanblade_->pnp_detection_points_3D_[2] =
  //   cv::Point3f(rune_params_->TWidth / 2.0, rune_params_->FanbladeCenter2Ttop, 0);
  // fanblade_->pnp_detection_points_3D_[3] =
  //   cv::Point3f(-rune_params_->TWidth / 2.0, rune_params_->FanbladeCenter2Ttop, 0);
  // if (fanblade_->center_.x > (*R_)[0].center_.x && fanblade_->center_.y >= (*R_)[0].center_.y)
  // {
  //   fanblade_->pnp_detection_points_2D_[0] = matched_moon.points_[1];
  //   fanblade_->pnp_detection_points_2D_[1] = matched_moon.points_[0];
  //   fanblade_->pnp_detection_points_2D_[2] = (*Ts_)[0].points_[2];
  //   fanblade_->pnp_detection_points_2D_[3] = (*Ts_)[0].points_[3];
  // } else if (fanblade_->center_.x >= (*R_)[0].center_.x &&
  //            fanblade_->center_.y < (*R_)[0].center_.y)
  // {
  //   fanblade_->pnp_detection_points_2D_[0] = matched_moon.points_[0];
  //   fanblade_->pnp_detection_points_2D_[1] = matched_moon.points_[3];
  //   fanblade_->pnp_detection_points_2D_[2] = (*Ts_)[0].points_[1];
  //   fanblade_->pnp_detection_points_2D_[3] = (*Ts_)[0].points_[2];
  // } else if (fanblade_->center_.x < (*R_)[0].center_.x &&
  //            fanblade_->center_.y <= (*R_)[0].center_.y)
  // {
  //   fanblade_->pnp_detection_points_2D_[0] = matched_moon.points_[3];
  //   fanblade_->pnp_detection_points_2D_[1] = matched_moon.points_[2];
  //   fanblade_->pnp_detection_points_2D_[2] = (*Ts_)[0].points_[0];
  //   fanblade_->pnp_detection_points_2D_[3] = (*Ts_)[0].points_[1];
  // } else
  // {
  //   fanblade_->pnp_detection_points_2D_[0] = matched_moon.points_[2];
  //   fanblade_->pnp_detection_points_2D_[1] = matched_moon.points_[1];
  //   fanblade_->pnp_detection_points_2D_[2] = (*Ts_)[0].points_[3];
  //   fanblade_->pnp_detection_points_2D_[3] = (*Ts_)[0].points_[0];
  // }

  if (!last_fanblade_->empty_)
  {
    cv::Rect2f now_rect       = fanblade_->moon_.rotated_rect_.boundingRect2f();
    cv::Rect2f last_rect      = last_fanblade_->moon_.rotated_rect_.boundingRect2f();
    cv::Rect2f rect_and       = now_rect | last_rect; /**< 矩形并集*/
    cv::Rect2f rect_intersect = now_rect & last_rect; /**< 矩形交集*/
    double iou = static_cast<double>(rect_intersect.area()) / static_cast<double>(rect_and.area());
    if (iou > IOU_thre_)
    {
      fanblade_->fanblade_statue_ = FanbladeStatue::MATCHING;
      // RCLCPP_INFO(this->get_logger(), "now-fanblade matched last-fanblade, IOU: %lf", iou);
    } else
    {
      fanblade_->fanblade_statue_ = FanbladeStatue::NO_MATCHING;
      // RCLCPP_INFO(this->get_logger(), "now-fanblade dont match last-fanblade, IOU: %lf", iou);
    }
  } else
  {
    fanblade_->fanblade_statue_ = FanbladeStatue::NO_MATCHING;
  }

  if (debug_ && debug_params_->rec_img_)
  {
    cv::circle(*img_rec_, (*centers)[0], 5, cv::Scalar(150, 47, 235), -1);
  }

  return true;
}

RecognitionNode::LightColor RecognitionNode::JudgeColor(const std::array<cv::Mat, 3> image_channels,
                                                        const cv::Rect2f & rect)
{
  const cv::Scalar scalar_red  = cv::mean(image_channels[2](rect));
  const cv::Scalar scalar_blue = cv::mean(image_channels[0](rect));

  return (scalar_red[0] > scalar_blue[0]) ? LightColor::RED : LightColor::BLUE;
}

#endif
}  // namespace rune
