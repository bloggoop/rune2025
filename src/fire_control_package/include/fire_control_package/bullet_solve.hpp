//
// Created by ZJZ0 on 25-5-3.
//

#ifndef BULLET_SOLVE_BULLET_SOLVE_HPP
#define BULLET_SOLVE_BULLET_SOLVE_HPP

#include <Eigen/Eigen>
#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <concepts>
#include <vector>
#include <tuple>


// namespace plt = matplotlibcpp;
namespace rm{
template <typename T>
concept FloatingPoint = std::is_floating_point_v<T>;

template <FloatingPoint T, bool IS_USE_RKF45 = true, bool IS_DEBUG = false>
class BulletSolve
{
public:
  using Second = std::chrono::duration<T, std::ratio<1>>;

  using Point2D = Eigen::Vector<T, 2>;
  using State = Eigen::Vector<T, 4>; // [x, y, vx, vy]
  struct BulletSolveParams // follow REP103
  {
    T bullet_v{};
    T bullet_m{};
    T bullet_r{};
    T g{};
    T rho{};
    T mu{};
    T kx{};
    T ky{};
  };
  struct CalcResult
  {
    T theta{};
    Second bullet_flight_time;
  };

  explicit BulletSolve(BulletSolveParams params)
  : params_{std::move(params)}
  {
    update_sectional_area();
    update_drag_force_k();
  }
  ~BulletSolve() = default;

  const auto& params() const noexcept { return params_; }

  void update_sectional_area() noexcept
  {
    sectional_area_ = PI * params_.bullet_r * params_.bullet_r;
    update_drag_force_k();
    // std::cout<< sectional_area_ <<std::endl;
  }

  void update_drag_force_k() noexcept
  {
    drag_force_k_ = HALF * params_.rho * sectional_area_ * params_.mu;
    // std::cout<< drag_force_k_<<std::endl;    
  }

  void set_bullet_r(const auto& bullet_r) noexcept
  {
    params_.bullet_r = bullet_r;
    update_sectional_area();
  }

  void set_rho(const auto& rho) noexcept
  {
    params_.rho = rho;
    update_drag_force_k();
  }

  void set_mu(const auto& mu) noexcept
  {
    params_.mu = mu;
    update_drag_force_k();
  }

  void set_bullet_v(const auto& bullet_v) noexcept
  {
    params_.bullet_v = bullet_v;
  }

  T calcPriorTheta(const Point2D& target_p)
  {
    const auto func=(target_p.y() + params_.g * target_p.x() * target_p.x() / params_.bullet_v / params_.bullet_v )/std::pow(target_p.y()*target_p.y()+target_p.x()* target_p.x(), 0.5);
    if(func >= -1 && func <= 1){
      const auto a = asin(func);
      const auto fi = atan2(target_p.y(),target_p.x());
      const auto prior_theta = ( a + fi) / 2;    //修改为五空气阻力模型
      return std::clamp(prior_theta, -PI_2/1.5, PI_2/1.5);
    }
    return 0;
    
  }

  std::tuple<State, Second> calcIter(const State& start_state, const Point2D& target_p)
  {
    auto start_iter_state = start_state;
    State prev_state = start_iter_state;
    Second bullet_flight_time{0};

    auto f = [&](const State& s) {
      const auto p[[maybe_unused]] = s.template head<2>();
      const auto vp = s.template tail<2>();
      const auto v = vp.norm();
      const auto drag_force = drag_force_k_ * (v * v);
      const auto ax = -drag_force * vp.x() / (params_.bullet_m * v);
      const auto ay = -params_.g - (drag_force * vp.y() / (params_.bullet_m * v));
      

      return State{vp.x(), vp.y(), ax, ay};


      
    };
    constexpr T a21 = 1.0/4.0;
    constexpr T a31 = 3.0/32.0, a32 = 9.0/32.0;
    constexpr T a41 = 1932.0/2197.0, a42 = -7200.0/2197.0, a43 = 7296.0/2197.0;
    constexpr T a51 = 439.0/216.0, a52 = -8.0, a53 = 3680.0/513.0, a54 = -845.0/4104.0;
    constexpr T a61 = -8.0/27.0, a62 = 2.0, a63 = -3544.0/2565.0, a64 = 1859.0/4104.0, a65 = -11.0/40.0;
    constexpr T b41 = 25.0/216.0, b43 = 1408.0/2565.0, b44 = 2197.0/4104.0, b45 = -1.0/5.0;
    constexpr T b51 = 16.0/135.0, b53 = 6656.0/12825.0, b54 = 28561.0/56430.0, b55 = -9.0/50.0, b56 = 2.0/55.0;
    Second dt = iter_dt_;
    
    bool is_downward = target_p.y() < 0;
    
    T deviation = 5.0;
    T calc_max = 100;
    
    for(int i = 0; i < calc_max; i++)
    {
      

      const auto k1 = f(start_iter_state);
      const auto k2 = f(start_iter_state + dt.count() * a21 * k1);
      const auto k3 = f(start_iter_state + dt.count() * (a31 * k1 + a32 * k2));
      const auto k4 = f(start_iter_state + dt.count() * (a41 * k1 + a42 * k2 + a43 * k3));
      const auto k5 = f(start_iter_state + dt.count() * (a51 * k1 + a52 * k2 + a53 * k3 + a54 * k4));
      const auto k6 = f(start_iter_state + dt.count() * (a61 * k1 + a62 * k2 + a63 * k3 + a64 * k4 + a65 * k5));
      const auto y4 = start_iter_state + dt.count() * (b41 * k1 + b43 * k3 + b44 * k4 + b45 * k5);
      const auto y5 = start_iter_state + dt.count() * (b51 * k1 + b53 * k3 + b54 * k4 + b55 * k5 + b56 * k6);
      const auto error = (y4 - y5).norm();

      Second best_dt;
      if (error < 1e-10){
        best_dt = max_dt;
      }
      else {
        best_dt = dt * safety_factor * std::pow (error_tolerance/error, 0.2);
        best_dt = std::clamp(best_dt, min_dt, max_dt);
      }
      if (error <= error_tolerance){
        prev_state = start_iter_state;
        start_iter_state = y5;
        bullet_flight_time += Second{dt};
        dt_log_.emplace_back(best_dt.count());
      if constexpr (IS_DEBUG) {
        auto& [tx, ty] = iter_data_;
        tx.emplace_back(start_iter_state[0]);
        ty.emplace_back(start_iter_state[1]);
      }

      if (start_iter_state[0] > target_p.x())
      {
        
        const T t = (target_p.x() - prev_state[0]) / (start_iter_state[0] - prev_state[0]);
        auto j = prev_state[1] + t * (start_iter_state[1] - prev_state[1]);
        State interpolated_state ={0, j, 0, 0};
       
        return {interpolated_state, bullet_flight_time - Second{dt * (1.0 - t)}};
      }
      
      if (is_downward) {
          
        if (start_iter_state[1] > target_p.y() + deviation) {
          return {start_iter_state, bullet_flight_time};  
        }
      } 
      else {

        if (start_iter_state[1] < target_p.y() - deviation) {
          
          return {start_iter_state, bullet_flight_time}; 
          
        }
      }
        dt = Second{best_dt};
      }
      else{
        dt = Second{best_dt};
      }
    }
    
  }

  std::optional<CalcResult> calcTheta(const Point2D& target_p)
{
  const auto dist = target_p.norm();
  if (dist < 1.0) {
    const auto theta = std::atan2(target_p.y(), target_p.x());
    const auto bullet_flight_time = Second {dist / params_.bullet_v};
    return CalcResult{theta, bullet_flight_time};
  }
  const auto prior_theta = calcPriorTheta(target_p); 
  std::clog << "prior_theta: " << rad2deg(prior_theta) << std::endl;
  auto theta = prior_theta;
  constexpr size_t iter_cnt_max = 30;
  

  T prev_y_err = std::numeric_limits<T>::max();
  size_t oscillation_count = 0;
  bool direction_changed = false;
  T last_theta_add = 0;

  for (size_t iter_cnt = 0; iter_cnt < iter_cnt_max; ++iter_cnt)
  {
    State start_state{
      0, 0,
      params_.bullet_v * std::cos(theta), params_.bullet_v * std::sin(theta)
    };

    const auto [current_state, bullet_flight_time] = calcIter(start_state, target_p);

    if constexpr (IS_DEBUG) {
      target_p_ = target_p;
      auto& [atx, aty] = iter_data_;
      // plt::plot(atx, aty);
    }

    const auto y_err = current_state[1] - target_p.y();
    if constexpr (IS_DEBUG) {
      std::clog << "y err: " << y_err << ", ";
      std::clog << "iter theta: " << rad2deg(theta) << std::endl;
    }
    
    const T tolerance = 0.005;
    if (std::abs(y_err) < tolerance)
    {
      if constexpr (IS_DEBUG) {
        std::clog << "Search cnt: " << iter_cnt << std::endl;       
      }
      return CalcResult{theta, bullet_flight_time};
    }
    
    // 检查震荡
    if (std::signbit(y_err) != std::signbit(prev_y_err) && iter_cnt > 0) {
      direction_changed = true;
      oscillation_count++;
    }
    
    // 如果震荡并且方向相反则调整
    T adjustment_factor = 60.0;
    if (direction_changed && oscillation_count > 1) {
      adjustment_factor = 30.0 / oscillation_count; // Gradually reduce factor
    }
    
   
    
    const auto theta_add = -(y_err) * deg2rad(adjustment_factor) / std::abs(target_p.x());

    
    T add_limit_min = params_.bullet_m < 0.005 ? deg2rad(0.05) : deg2rad(0.01);
    T add_limit_max = params_.bullet_m < 0.005 ? deg2rad(10.0) : deg2rad(5.0);
    //THE KEY PORINT!!! BASED ON THE EXPERIMENT
    
    auto limited_theta_add = theta_add;

    if (std::abs(limited_theta_add) > add_limit_max) {
      limited_theta_add = std::copysign(add_limit_max, limited_theta_add);
    }

    if (std::abs(limited_theta_add) < add_limit_min) {
      limited_theta_add = std::copysign(add_limit_min, limited_theta_add);
    }
    
    theta += limited_theta_add;

    last_theta_add = limited_theta_add;

    prev_y_err = y_err;

    if (!(-PI_2 < theta && theta < PI_2)) {
      if constexpr (IS_DEBUG) {

        std::clog << "Search cnt: " << iter_cnt << std::endl;

        std::cerr << "theta search out of range: " << rad2deg(theta) << std::endl;

      }
      return std::nullopt;
    }

    if (theta > PI_2 || std::isnan(theta)) {

    // std::cerr << "theta search out of range: " << theta << "\n";

    return std::nullopt;  // 无解
}

  }

  return std::nullopt;
}

  static constexpr auto deg2rad(auto deg) noexcept -> T
  {
    constexpr T DEG_TO_RAD = static_cast<T>(PI / 180.0);
    return deg * DEG_TO_RAD;
  }

  static constexpr auto rad2deg(auto rad) noexcept -> T
  {
    constexpr T RAD_TO_DEG = static_cast<T>(180.0 / PI);
    return rad * RAD_TO_DEG;
  }

  auto iter_data() const noexcept { return iter_data_; }

  void show_plot()
  {
    if constexpr (IS_DEBUG) {
      const auto& [atx, aty] = iter_data();
    //   plt::plot(atx, aty, "b.");
    //   plt::plot(std::vector{target_p_.x()}, std::vector{target_p_.y()}, "r.");
    //   plt::plot(std::vector{0}, std::vector{0}, "r.");
    //   // plt::show();
    //   plt::save("./res.png");
    //   plt::close();
    // plt::figure();
    // plt::plot(dt_log_, "g-");
    // plt::title("Adaptive Time Step per Iteration");
    // plt::ylabel("dt (s)");
    // plt::xlabel("Step Index");
    // plt::grid(true);
    // plt::save("./dt_plot.png");
    // plt::close();
    }
  }

private:
  BulletSolveParams params_;
  static constexpr T HALF = static_cast<T>(0.5);
  static constexpr T PI = static_cast<T>(M_PI);
  static constexpr T PI_2 = static_cast<T>(M_PI_2);

  T sectional_area_{};
  T drag_force_k_{};
  Second iter_dt_{0.005};
  Second min_dt {1e-6};          
  Second max_dt {0.08};              
  T error_tolerance = 1e-7;        
  T safety_factor = 0.9;        
  std::vector<T> dt_log_;  // 记录每步的动态步长

  // Debug
  std::tuple<std::vector<T>, std::vector<T>> iter_data_{};
  Point2D target_p_{};
};
}
#endif //BULLET_SOLVE_BULLET_SOLVE_HPP

//当弹丸的质量过小，会出现阻力相对过大，导致触发drop，calcIter提前停止搜索。（实际情况一般不会出现）
//解决向下发射的弹道问题（已解决，增加对于target_p.y的正负判断，并且都要取适当偏移值）
//遇到target.x的距离过大或者bullet_m过小，会提前坠落，不需要根据y的正负修改prior_theta，就可以实现theta不收敛，从而退出theta的计算
// //震荡问题：在输出日志中可以看到，theta值在迭代过程中在两个非常接近的值之间来回震荡。这表明计算中存在稳定性问题。
// 收敛条件：代码使用的收敛条件是std::abs(y_err) < 0.001，但是由于theta调整的方式，当误差接近阈值时，会导致来回震荡。
// theta调整策略：当前的theta调整使用公式theta_add = -(y_err) * deg2rad(60) / std::abs(target_p.x())，这个公式在某些情况下可能会导致过度调整。
//可能的解决方案：1.动态theda调整策略，检测是否出现震荡。()、
                // 2.放宽收敛条件（采用这个）
//theda的搜索算法改为正常建模的牛顿
//迭代法
//加最大limited_add
//we need the adjustment factor to make sure every time we search for the theta in a safe range, not reduce or increase too much and cause the oscilation.
//还是用了动态theta调整这个策略，不用的话有些参数一改就跑起来出问题，屈服了。