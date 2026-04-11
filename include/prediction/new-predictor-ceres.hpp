#ifndef PREDICTOR_CERES_HPP_
#define PREDICTOR_CERES_HPP_

#include <ceres/ceres.h>
#include <Eigen/Eigen>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
// #include <rclcpp/rclcpp.hpp>

namespace rune
{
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
  bool big_rune_pre_ready_ = false;
  bool update_ = false;
  // 规则模型：spd = a*sin(ω*t) + b ，角度是速度的积分：angle = ∫spd·dt + E
  // 积分后模型：angle = -a/ω * cos(ω*t) + b*t + E 
  // params --> [a(振幅), ω(角速度), b(线性项), E(积分常数)]
  struct CostFunctor
  {
    CostFunctor(double angle, double time) : angle_(angle), time_(time) {}

    template <typename T>
    bool operator()(const T * const params, T * residual) const
    {
      // 积分后的角度模型：-a/ω * cos(ω*t) + b*t + E
      residual[0] = angle_ - (-params[0]/params[1] * ceres::cos(params[1] * time_) + 
                              params[2] * time_ + params[3]);
      return true;
    }

  private:
    const double angle_;  
    const double time_;   
  };

  // 规则约束：a∈[0.780,1.045], ω∈[1.884,2.000], b=2.090-a
  struct RuleConstraint {
    RuleConstraint() {}

    template <typename T>
    bool operator() (const T* const params, T* residual) const {
      // a 的范围约束：0.780 ≤ a ≤ 1.045
      residual[0] = (T(0.780) - params[0] > T(0.0)) ? T(0.780) - params[0] : T(0.0);
      residual[1] = (params[0] - T(1.045) > T(0.0)) ? params[0] - T(1.045) : T(0.0);

      // ω 的范围约束：1.884 ≤ ω ≤ 2.000
      residual[2] = (T(1.884) - params[1] > T(0.0)) ? T(1.884) - params[1] : T(0.0);
      residual[3] = (params[1] - T(2.000) > T(0.0)) ? params[1] - T(2.000) : T(0.0);

      // b = 2.090 - a 的约束：b + a - 2.090 = 0
      residual[4] = params[2] + params[0] - T(2.090);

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

  void getParams(double (&params)[4]) const  // 参数改为4个：[a, ω, b, E]
  {
    std::copy(std::begin(params_), std::end(params_), std::begin(params));
  }

  void reset()
  {
    // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "reset params to initial values");
    problem_.reset();
    options_.reset();
    summary_.reset();
    problem_ = std::make_unique<ceres::Problem>();
    options_ = std::make_unique<ceres::Solver::Options>();
    summary_ = std::make_unique<ceres::Solver::Summary>();
    big_rune_pre_ready_ = false;
    // 初始参数：[a, ω, b, E]，b=2.090-a
    params_[0] = 0.910;    // a初始值（取中间值）
    params_[1] = 1.942;    // ω初始值（取中间值）
    params_[2] = 2.090 - 0.910; // b=2.090-a
    params_[3] = 0.0;      // E初始值
  }

private:
  void solve();

  bool isnormal() const;

  double spd_small_ = static_cast<double>((M_PI) / 3.0); /**< 小符角速度*/
  const double pre_angle_offset_small_ = 2.7 / 180.0 * M_PI;
  const double pre_angle_offset_big_ = -0.3/180*M_PI;

  size_t time_cost_{};

  double angles_sequence_[queue_length]{};
  double times_sequence_[queue_length]{};
  double params_[4]{};  // [a, ω, b, E]

  std::unique_ptr<ceres::Problem> problem_           = std::make_unique<ceres::Problem>();
  std::unique_ptr<ceres::Solver::Options> options_   = std::make_unique<ceres::Solver::Options>();
  std::unique_ptr<ceres::Solver::Summary> summary_   = std::make_unique<ceres::Solver::Summary>();
};

template <int queue_length>
void PredictorCeres<queue_length>::update(
  const std::vector<double> & angles,
  const std::vector<double> & times)
{
  std::copy(angles.begin(), angles.end(), std::begin(angles_sequence_));
  std::copy(times.begin(), times.end(), std::begin(times_sequence_));
}

template <int queue_length>
void PredictorCeres<queue_length>::solve()
{
  // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "start solving with rule-based model");
  Timer timer{};

  // 添加数据残差块
  for (int i = 0; i < queue_length; ++i)
  {
    problem_->AddResidualBlock(
      new ceres::AutoDiffCostFunction<CostFunctor, 1, 4>(
        new CostFunctor(angles_sequence_[i], times_sequence_[i])),
      new ceres::CauchyLoss(1.0), params_);  
  }

  // 添加规则约束：a、ω范围 + b=2.090-a
  problem_->AddResidualBlock(
      new ceres::AutoDiffCostFunction<RuleConstraint, 5, 4>(  // 5个残差：a上下限、ω上下限、b+a约束
        new RuleConstraint()), 
      new ceres::CauchyLoss(0.5), params_);

  options_->linear_solver_type = ceres::DENSE_QR;
  options_->minimizer_progress_to_stdout = false;  

  ceres::Solve(*options_, problem_.get(), summary_.get());

  time_cost_ = timer.end();

  // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "Ceres solver brief report: %s", summary_->BriefReport().c_str());
}

template <int queue_length>
bool PredictorCeres<queue_length>::isnormal() const
{
  if (
    !std::isnormal(params_[0]) || !std::isnormal(params_[1]) || 
    !std::isnormal(params_[2]) || !std::isnormal(params_[3])
  )
  {
    // RCLCPP_WARN(rclcpp::get_logger("PredictorCeres"), "params contain invalid value");
    return false;
  }

  double init_params[4] = {0.910, 1.942, 2.090-0.910, 0.0};
  if (std::equal(std::begin(params_), std::end(params_), std::begin(init_params)))
  {
    // RCLCPP_WARN(rclcpp::get_logger("PredictorCeres"), "params not updated from initial values");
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
    return (spd_small_-0.1 )* pre_time * 1.0e-3 + pre_angle_offset_small_;
  }
  else
  {
    // throw std::runtime_error("Rune-Predictor-Ceres Error: RuneStatue does not match.");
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
  // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "Predicting angle for big rune (rule-based model)");
  if (!big_rune_pre_ready_)
  {
    solve();
    // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "solve done");
    double loss = summary_->final_cost;

    // 检查拟合是否符合规则（残差足够小）
    if (loss < 0.8 && summary_->BriefReport().find("NO_CONVERGENCE") == std::string::npos)
    {
      // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "solve success, loss = %f", loss);
      std::cout<<"solve success, loss = "<<loss<<std::endl;
      big_rune_pre_ready_ = true;
    }
    else
    {
      // RCLCPP_WARN(rclcpp::get_logger("PredictorCeres"), "solve failed, loss = %f", loss);
      reset();
      return init_angle;
    }

    if (!isnormal())
    {
      // RCLCPP_WARN(rclcpp::get_logger("PredictorCeres"), "params are abnormal, using init_angle");
      big_rune_pre_ready_ = false;
      return init_angle;
    }

    // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"),"fitted params: a=%.3f, ω=%.3f, b=%.3f, E=%.3f", 
                // params_[0], params_[1], params_[2], params_[3]);
  }

  const double predict_time = now_time + pre_time;

  // 用规则模型计算预测角度和当前角度
  const double pre_angle = -params_[0]/params_[1] * ceres::cos(params_[1] * predict_time) + 
                           params_[2] * predict_time + params_[3];
  const double now_angle = -params_[0]/params_[1] * ceres::cos(params_[1] * now_time) + 
                           params_[2] * now_time + params_[3];

  // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "predict_time=%.3f, now_time=%.3f, pre_angle=%.3f°，now_angle=%.3f°",
              // predict_time, now_time, pre_angle*180/M_PI, now_angle*180/M_PI);

  // 处理角度差（确保在[-π, π]范围内）
  double dif_angle = pre_angle - now_angle;
  dif_angle = std::fmod(dif_angle, 2*M_PI);  
  if (dif_angle > M_PI) dif_angle -= 2*M_PI;  
  dif_angle = std::abs(dif_angle);  

  // RCLCPP_INFO(rclcpp::get_logger("PredictorCeres"), "predicted angle difference: %.3f°", dif_angle*180/M_PI);

  // 时间误差约束：实际与预测的时间误差≤500ms（此处可扩展验证逻辑）
  // if (/* 误差超过500ms */) { /* 处理逻辑 */ }

  return dif_angle;
}

}  // namespace rune

#endif  // PREDICTOR_CERES_HPP_