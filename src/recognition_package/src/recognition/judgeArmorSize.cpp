
#include "recognition_package/recognition.hpp"

namespace rm
{
    ArmorSize Recognition::judgeArmorSize(const std::array<cv::Point2d, 4> &angle_points) const
    {
        double width1 = square((angle_points[0].x - angle_points[1].x)) + square((angle_points[0].y - angle_points[1].y));
        double height1 = square((angle_points[1].x - angle_points[2].x)) + square((angle_points[1].y - angle_points[2].y));
        double width2 = square((angle_points[3].x - angle_points[2].x)) + square((angle_points[3].y - angle_points[2].y));
        double height2 = square((angle_points[0].x - angle_points[3].x)) + square((angle_points[0].y - angle_points[3].y));
        double w_hRatio = cv::max(width1, width2) / cv::min(height1, height2);

        return 1.5 * 2 < w_hRatio ? ArmorSize::SMALL : ArmorSize::BIG;
    }
}