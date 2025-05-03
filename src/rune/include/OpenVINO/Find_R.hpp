#include <Eigen/Dense>
#include <vector>
#include <memory>
#include <unordered_set>
#include <opencv2/opencv.hpp>
#include <exception>

namespace rune {
  class RDetecter {
    public:
      // enum class VectorTarget {
      //   POSITIVE, /**正向 */
      //   NEGATIVE, /**反向 */
      //   NONE      /**未知 */
      // };
      
      struct WaterfallLightAndR
      {
        float dist_2_target_;
        Eigen::Vector2f target_vector_;
        cv::Rect2f Rect_;
        cv::Point2f center_;
       
        WaterfallLightAndR (float dist_2_target, Eigen::Vector2f target_vector, cv::Rect2f Rect, cv::Point2f center) :
                          dist_2_target_(dist_2_target), target_vector_(target_vector), Rect_(Rect), center_(center)
        {
        }
  
        WaterfallLightAndR () = default;
        ~WaterfallLightAndR () = default;
      };
  
      struct WaterfallLightParams
      {
        double WaterfallLightMinArea = 150.0;
        double WaterfallLightMaxArea = 700.0;
        double WaterfallLightMinAspectRatio = 0.5;
        double WaterfallLightMaxAspectRatio = 1.5;
        double WaterfallLightMinROF = 0.5;
        double WaterfallLightMaxROF = 1.0;
        double WaterfallLightMaxDistanceDiff = 20.0;
        double dist_2_target_min = 100.0;
        double dist_2_target_max = 350.0;
      };
  
      using Hierarchies = std::vector<cv::Vec4i>;
      using Contours = std::vector<std::vector<cv::Point>>;
      using WaterfallLight_Rs = std::vector<WaterfallLightAndR>;
  
      std::shared_ptr<Contours> contours_ = std::make_shared<Contours>();
      std::shared_ptr<Hierarchies> hierarchies_ = std::make_shared<Hierarchies>();
      std::shared_ptr<WaterfallLight_Rs> waterfall_light_and_Rs_ = std::make_shared<WaterfallLight_Rs>();
      std::shared_ptr<WaterfallLightParams> waterfall_light_params_ = std::make_shared<WaterfallLightParams>();
      std::shared_ptr<RDetecter::WaterfallLightAndR> R_ = std::make_shared<RDetecter::WaterfallLightAndR>();
      void draw_WaterfallLight_Rs(cv::Mat& img, const WaterfallLight_Rs& waterfall_lights);
  
      void FindR (cv::Mat& img);
      
      void setTarget(cv::Point2f target_center);
      RDetecter () = default;
      ~RDetecter () = default;
  
    /**
     * @brief 在图像上绘制识别错误的轮廓和相关参数
     * @param img 输入的图像，轮廓将在此图像上绘制
     * @param Contour 要绘制的轮廓点集
     * @param TextLeftCenter 文本左上角中心点坐标，用于确定文本位置
     * @param param_name 错误参数名
     * @param value 相关参数值
     */
      static inline void
      drawWrongContours(
        bool                           is_draw,
        cv::Mat                      & img,
        const std::vector<cv::Point> & Contour,
        const cv::Point2f            & TextLeftCenter,
        const std::string            & param_name,
        const double                   value)
      {
        if (is_draw)
        {
          std::vector<std::vector<cv::Point>> wrongContours;
          wrongContours.push_back(Contour);
          cv::drawContours(img, wrongContours, -1, cv::Scalar(144, 238, 144), 1);
          cv::putText(
            img,
            param_name + ": " + std::to_string(value),
            cv::Point2f(TextLeftCenter.x - 40, TextLeftCenter.y - 5),
            cv::FONT_HERSHEY_SIMPLEX,
            0.6,
            cv::Scalar(255, 255, 255),
            1,
            4);
          wrongContours.pop_back();
        }
      }
  
      /**
       * @brief 检查三点是否近似共线
       * 
       * @param tol 阈值
       * @return true 共线
       * @return false 不共线
       */
      static inline bool
      is_collinear(cv::Point2f p1, cv::Point2f p2, cv::Point2f p3) 
      {
        cv::Vec2f v1{p2.x - p1.x, p2.y - p1.y};
        cv::Vec2f v2{p3.x - p2.x, p3.y - p2.y};
        v1 = cv::normalize(v1);
        v2 = cv::normalize(v2);
        const double angle = std::acos(v1.dot(v2));
        return std::abs(angle) < 2.0 / 180.0 * M_PI ||
               std::abs(angle) > 178.0 / 180.0 * M_PI;
      }
  
      template <typename T>
      double square(const T & p) const
      {
        return p * p;
      }
  
      template <typename T>
      double dist2D(const T & p1, const T & p2) const
      {
        return std::sqrt(square(p1.x - p2.x) + square(p1.y - p2.y));
      }

      
  
    private:
      cv::Point2f target_center_;
      Eigen::Vector2f target_vec_{0,0};
      // std::unique_ptr<std::vector<Eigen::Vector2f>> vectors_;
      std::unique_ptr<cv::Mat> img_bin_ = std::make_unique<cv::Mat>();
      std::unique_ptr<cv::Mat> img_rec_ = std::make_unique<cv::Mat>();
      // std::unique_ptr<std::vector<cv::Mat>> raw_channels_ = std::make_unique<std::vector<cv::Mat>>();
      
      void preprocess (cv::Mat& img);
  
      void findWaterfallLightAndR();
  };
}
