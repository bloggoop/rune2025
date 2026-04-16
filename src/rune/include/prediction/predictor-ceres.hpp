#ifndef PREDICTOR_CERES_HPP_
#define PREDICTOR_CERES_HPP_

#include <ceres/ceres.h>

#include <Eigen/Eigen>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>

#include <rclcpp/rclcpp.hpp>

namespace rune
{
/**
 * @brief 用于描述扇叶状态
 */
enum class RuneStatue
{
  NONE,  /**< 空*/
  SMALL, /**< 小符模式*/
  BIG    /**< 大符模式*/
};

class Timer
{
public:
  Timer() { start_ = std::chrono::high_resolution_clock::now(); }
  ~Timer() = default;

  size_t end()
  {
    end_ = std::chrono::high_resolution_clock::now();
    return static_cast<size_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(end_ - start_).count());
  }

private:
  std::chrono::high_resolution_clock::time_point start_;
  std::chrono::high_resolution_clock::time_point end_;
};

template <int queue_length = 200>
class PredictorCeres
{
public:
  bool big_rune_pre_ready_  = false;
  bool update_    = false;
  // func  --> angle = B * sin(omega * t) + C * cos(omega * t) + b * t + c
  // params --> [B, omega, C, b, c]
  struct CostFunctor
  {
    CostFunctor(double angle, double time) : angle_(angle), time_(time) {}

    template <typename T>
    bool operator()(const T * const params, T * residual) const
    {
      residual[0] =
        angle_ - (params[0] * ceres::sin(params[1] * time_) +
                  params[2] * ceres::cos(params[1] * time_) + params[3] * time_ + params[4]);
      return true;
    }

  private:
    const double angle_;
    const double time_;
  };

  struct InequalityConstraint {
    InequalityConstraint() {}

    template <typename T>
    bool operator() (const T* const params, T* residual) const {
      const T kEpsilon = T(1e-10); // 添加一个小的保护值
      T square = params[0] * params[0] + params[2] * params[2] + kEpsilon;
      T expr = params[1] * ceres::sqrt(square) + params[3];

      residual[0] = (T(2.0) - expr > T(0.0)) ? T(2.0) - expr : T(0.0);
      residual[1] = (expr - T(2.2) > T(0.0)) ? expr - T(2.2) : T(0.0);

      return true;
    }
  };

  void update(
    const std::vector<double> & angles,
    const std::vector<double> & times);

  double predict(const double time,
                 const double pre_time,
                 const RuneStatue & rune_statue,
                 const double init_angle);

  double bigPredict(const double now_time, const double pre_time, const double init_angle);

  double smallPredict(double pre_time);

  size_t getTimeCost() const { return time_cost_; }

  double getOmega() const { return params_[1]; }

  void getParams(double (&params)[5]) const
  {
    std::copy(std::begin(params_), std::end(params_), std::begin(params));
  }

  void reset()
  {
    RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "reset params");
    problem_.reset();
    options_.reset();
    summary_.reset();
    problem_ = std::make_unique<ceres::Problem>();
    options_ = std::make_unique<ceres::Solver::Options>();
    summary_ = std::make_unique<ceres::Solver::Summary>();
    big_rune_pre_ready_ = false;
    params_[0] = 0.0;
    params_[1] = 1.942;
    params_[2] = 0.0;
    params_[3] = 1.06;
    params_[4] = 0.0;
  }

private:
  void solve();

  bool isnormal() const;

  double spd_small_ = static_cast<double>((M_PI) / 3.0); /**< 小符角速度*/
  double spd_big_ = static_cast<double>((M_PI / 3.0 * 1.2));
  const double pre_angle_offset_small_ = 0.0 / 180.0 * M_PI;
  const double pre_angle_offset_big_ = -0.3/180*M_PI;

  size_t time_cost_{};

  double angles_sequence_[queue_length]{};
  double times_sequence_[queue_length]{};
  double params_[5]{0.0, 1.942, 0.0, 1.06, 0.0};

  std::unique_ptr<ceres::Problem> problem_           = std::make_unique<ceres::Problem>();
  std::unique_ptr<ceres::Solver::Options> options_   = std::make_unique<ceres::Solver::Options>();
  std::unique_ptr<ceres::Solver::Summary> summary_   = std::make_unique<ceres::Solver::Summary>();
};

template <int queue_length>
void PredictorCeres<queue_length>::update(
  const std::vector<double> & angles, const std::vector<double> & times)
{
  std::copy(angles.begin(), angles.end(), std::begin(angles_sequence_));
  std::copy(times.begin(), times.end(), std::begin(times_sequence_));
}

template <int queue_length>
void PredictorCeres<queue_length>::solve()
{
  RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "start solving");
  Timer timer{};

  for (int i = 0; i < queue_length; ++i)
  {
    problem_->AddResidualBlock(
      new ceres::AutoDiffCostFunction<CostFunctor, 1, 5>(
        new CostFunctor(angles_sequence_[i], times_sequence_[i])),
      new ceres::CauchyLoss(0.5), params_);
  }

  // problem_ -> SetParameterUpperBound(params_, 0, 0.8);
  // problem_ -> SetParameterLowerBound(params_, 0, 0.2);
  // problem_ -> SetParameterUpperBound(params_, 1, 1.6);
  // problem_ -> SetParameterLowerBound(params_, 1, 2.1);
  // problem_ -> SetParameterUpperBound(params_, 2, 1.45);
  // problem_ -> SetParameterLowerBound(params_, 2, 0.9);
  problem_ ->AddResidualBlock(
      new ceres::AutoDiffCostFunction<InequalityConstraint, 2, 5>(
        new InequalityConstraint()), 
      new ceres::CauchyLoss(0.5), params_);

  problem_->SetParameterUpperBound(params_, 0, 0.8);
  problem_->SetParameterLowerBound(params_, 0, -0.8);
  problem_->SetParameterUpperBound(params_, 1, 2.1);
  problem_->SetParameterLowerBound(params_, 1, 1.5);
  problem_->SetParameterUpperBound(params_, 2, 0.8);
  problem_->SetParameterLowerBound(params_, 2, -0.8);
  problem_->SetParameterUpperBound(params_, 3, 1.6);
  problem_->SetParameterLowerBound(params_, 3, 0.8);
  options_->linear_solver_type = ceres::DENSE_QR;
  options_->minimizer_progress_to_stdout = false;

  ceres::Solve(*options_, problem_.get(), summary_.get());

  time_cost_ = timer.end();

  RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "Ceres solver brief report: %s", summary_->BriefReport().c_str());
}

template <int queue_length>
bool PredictorCeres<queue_length>::isnormal() const
{
  if (
    !std::isnormal(params_[0]) || !std::isnormal(params_[1]) || !std::isnormal(params_[2]) ||
    !std::isnormal(params_[3]) 
    || !std::isnormal(params_[4])
  )
  {
    return false;
  }

  double init_params[5]{0.0, 1.942, 0.0, 1.06, 0.0};
  if (std::equal(std::begin(params_), std::end(params_), std::begin(init_params)))
  {
    RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "PredictorCeres: params_ is equal");
    return false;
  }
  return true;
}

template <int queue_length>
double PredictorCeres<queue_length>::predict(const double time,
                                             const double pre_time,
                                             const RuneStatue & rune_statue,
                                             const double init_angle)
{
  if (rune_statue == RuneStatue::BIG)
  {
    return bigPredict(time, pre_time, init_angle) + pre_angle_offset_big_;
  }
  else if (rune_statue == RuneStatue::SMALL)
  {
    return (spd_small_-0.15) * pre_time * 1.0e-3 + pre_angle_offset_small_;
  }
  else
  {
    throw std::runtime_error("Rune-Predictor-Ceres Error: RuneStatue does not match.");
  }
}  

template <int queue_length>
double PredictorCeres<queue_length>::smallPredict(double pre_time) {
  return spd_small_ * pre_time;
}

template <int queue_length>
double PredictorCeres<queue_length>::bigPredict(const double now_time,
                                                  const double pre_time,
                                                  const double init_angle)
{
  RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "PredictorCeres: predicting angle for big rune");
  // params_[4] = init_angle;
  if (!big_rune_pre_ready_)
  {
    solve();
    RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "PredictorCeres: solve done");
    double loss = summary_->final_cost;

    // 通过查看是否收敛和loss大小判断是否拟合成功
    if (loss < 0.5 && summary_->BriefReport().find("NO_CONVERGENCE") == std::string::npos)
    {
      RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "PredictorCeres: solve success, loss = %f", loss);
      big_rune_pre_ready_ = true;
    }
    else
    {
      RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "PredictorCeres: solve failed, loss = %f", loss);
      reset();
      return init_angle;
    }

    if (!isnormal())
    {
      RCLCPP_INFO (rclcpp::get_logger("PredictorCeres"), "PredictorCeres: params_ is not normal, params: %f, %f, %f, %f, %f", params_[0], params_[1], params_[2], params_[3], params_[4]);
      big_rune_pre_ready_ = false;
      return init_angle;
    }

    RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "PredictorCeres: params_ = [%f, %f, %f, %f, %f]", params_[0], params_[1], params_[2], params_[3], params_[4]);
  }

  double all_time = now_time + pre_time;
  double init_time = now_time;
  // all_time = all_time;
  double pre_angle = params_[0] * ceres::sin(params_[1] * all_time) +
                     params_[2] * ceres::cos(params_[1] * all_time) + params_[3] * all_time +
                     params_[4];
            
  double now_angle = params_[0] * ceres::sin(params_[1] * init_time) +
                     params_[2] * ceres::cos(params_[1] * init_time) + params_[3] * init_time +
                     params_[4];
  // double pre_angle = params_[0] * ceres::cos(params_[1]*init_time) + 
  //                   params_[2]*init_time + params_[3];
  // double now_angle = params_[0] * ceres::cos(params_[1]*init_time) + 
  //                   params_[2]*init_time + params_[3];
  RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "PredictorCeres: all_time = %f, init_time = %f, pre_angle: %f, now_angle = %f", all_time, init_time, all_time, init_time,  (pre_angle*180/M_PI), (now_angle/M_PI*180));
  if (!std::isnormal(pre_angle))
  {
    pre_angle = init_angle;
    throw std::runtime_error("Rune-Predictor-Ceres Error: pre_angle is not normal.");
    RCLCPP_INFO(rclcpp::get_logger("predictorCeres"), "pre_angle is %f",pre_angle);
  }
  // if(pre_angle > 2*M_PI){
  //   pre_angle = std::fmod(pre_angle, 2*M_PI);
  // }
  double dif_angle = abs(pre_angle - now_angle);
  if(dif_angle > M_PI) 
  {
    dif_angle = 2*M_PI - dif_angle;
  }
  RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "PredictorCeres: dif_angle = %f", dif_angle/M_PI*180);

  return dif_angle;

  // return pre_time * params_[3];
}

}  // namespace rune

#endif  // PREDICTOR_CERES_HPP_