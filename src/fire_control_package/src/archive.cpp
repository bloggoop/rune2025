#include "fire_control_package/fire_control_node.hpp"
// #include <stdexcept>
// #include <cmath>


namespace rm
{
inline double linearInterpolation(double x0, double y0, double x1, double y1, double x) 
{
  return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}

void FireControlNode::load_spin_units(const rm_msg::TrackedSpinningUnits::ConstSharedPtr & tracked_units)
{
  size_t num_armors = 10;   
  size_t num_samples = 1000;

  if (ready_tr_yaw.size() == 0)
  {
    for (size_t i = 0; i < num_armors; ++i) 
    {
      std::vector<GimbalInformation> inner_vector;
      inner_vector.reserve(num_samples);
      select_pitch.push_back(inner_vector);
      all_yaw.push_back(inner_vector);
      ready_tr_yaw.push_back(inner_vector);
    }
  }

  for (int unit_id = 0; unit_id < 8; ++unit_id)
  {
    if (tracked_units->tracked_units.at(unit_id).is_tracked)
    {
      spinning_target_status_.tracked_units.at(unit_id) = tracked_units->tracked_units.at(unit_id);
      all_yaw.at(unit_id).clear();
      select_pitch.at(unit_id).clear();
      select_pitch.at(unit_id).reserve(num_samples);
      all_yaw.at(unit_id).reserve(num_samples);
      const int recentLinearChange = linear_chi_change_time_.at(unit_id).size();
      bool isCVModel = (model_type == TrackerModelType::CV_MODEL);
      if (
        recentLinearChange >= (isCVModel? shoot_params_.change_threshold_up :shoot_params_.change_threshold_down) &&
        std::abs(spinning_target_status_.tracked_units.at(unit_id).spinning_state.dtheta) >= (isCVModel ? shoot_params_.speed_threshold_up : shoot_params_.speed_threshold_down))
      {
        get_yaw_queue(unit_id);
      }
    }
  }
}

FireControlNode::SpinResultUnit FireControlNode::get_yaw(rclcpp::Time time)
{
  if (id_lock_ == -1) return SpinResultUnit();
  if (spinning_target_status_.tracked_units.empty()) return SpinResultUnit();
  if (!spinning_target_status_.tracked_units.at(id_lock_).is_tracked) return SpinResultUnit();
 
  if(all_yaw[id_lock_].empty()) return SpinResultUnit();
  if(select_pitch[id_lock_].empty()) return SpinResultUnit();
  
  SpinResultUnit result;
  auto it_yaw = std::find_if(
    all_yaw[id_lock_].begin(), 
    all_yaw[id_lock_].end(), 
    [&time](const auto& entry) {
        return entry.yaw_stamp.seconds() >= time.seconds();
    }
    );

  auto it_pitch = std::find_if(
    select_pitch[id_lock_].begin(), 
    select_pitch[id_lock_].end(), 
    [&time](const auto& entry) {
        return entry.yaw_stamp.seconds() >= time.seconds();
    }
    );
  const auto& left_yaw_data = *(it_yaw-1);   
  const auto& right_yaw_data = *it_yaw; 
  double x0_yaw = left_yaw_data.yaw_stamp.seconds(); 
  double y0_yaw = left_yaw_data.yaw;  
  double x1_yaw = right_yaw_data.yaw_stamp.seconds(); 
  double y1_yaw = right_yaw_data.yaw; 

  const auto& left_pitch_data = *(it_pitch-1);   
  const auto& right_pitch_data = *it_pitch; 
  double x0_pitch = left_pitch_data.yaw_stamp.seconds(); 
  double y0_pitch= left_pitch_data.yaw;  
  double x1_pitch = right_pitch_data.yaw_stamp.seconds(); 
  double y1_pitch = right_pitch_data.yaw;
  double id_0 = left_pitch_data.next_armor_id;
  double id_1 = right_pitch_data.next_armor_id;

  if((it_yaw+25)->next_armor_id != -1)  select_id = 1; //2ms加一次可以修改
  else select_id = 2;

  result.aim_yaw = linearInterpolation(x0_yaw,y0_yaw,x1_yaw,y1_yaw,time.seconds());
  if(id_0 != id_1) result.aim_pitch=  y1_pitch;
  else result.aim_pitch = linearInterpolation(x0_pitch,y0_pitch,x1_pitch,y1_pitch,time.seconds());

  return result;
}

void FireControlNode::get_yaw_queue(int unit_id)
{ 
  std::vector<std::pair<rclcpp::Time, rclcpp::Time>> tr_time_que; //轨迹规划中用来拼接时间用
  std::vector<GimbalInformation> Storage_splicing_yaw ;  //用来轨迹规划拼接用的yaw
  std::vector<GimbalInformation> trajectory_armor;     //进行角度限制后的yaw轴角度
  std::vector<GimbalInformation> select_trajectory_armor;   //云台yaw的数据
  next_armor_id = -1;
  compare_id = -1; 
  SpinResultUnit result;
  const auto trackType = spinning_target_status_.tracked_units.at(unit_id).unit_type;
  result.observe_state = spinning_target_status_.tracked_units.at(unit_id).spinning_state;
  result.observe_stamp = spinning_target_status_.tracked_units.at(unit_id).header.stamp;
  result.now_stamp = this->now();
  const double observe_2_now = (result.now_stamp - result.observe_stamp).seconds();
  result.now_state = updateSpinStatus(result.observe_state, observe_2_now);
  {  // 粗预测
    const double now_2_fire = shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
    const auto fire_state = updateSpinStatus(result.now_state, now_2_fire);
    const double horizontal_center_dist = std::sqrt(
    fire_state.center_x * fire_state.center_x +
    fire_state.center_y * fire_state.center_y);
    bullet_solve_->bulletCompensation(
      horizontal_center_dist,
      fire_state.z1,
      0,
      shoot_params_.bullet_speed,
      result.bullet_flight_time);
  }
 { 
  Eigen::Vector<double, 5> armor[4];
  int armor_cnt = 0;
  const double now_2_hit = shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time + result.bullet_flight_time;
  result.hit_state = updateSpinStatus(result.now_state, now_2_hit);
  const auto getArmor = [&result](double angle, double z, double r, double orgAngle)
  {
  r = std::clamp(r, 0., 1.);
  return Eigen::Vector<double, 5>(
    result.hit_state.center_x - r * std::cos(angle),
    result.hit_state.center_y - r * std::sin(angle),
    z,
    r,
    orgAngle);
   };
  if (
  trackType == "Hero" ||
  trackType == "Engineer" ||
  trackType == "Sentry" ||
  trackType == "ODWInfantry")
  {
    armor_cnt = 4;
    armor[0] = getArmor(result.hit_state.theta,            result.hit_state.z1, result.hit_state.r1, result.now_state.theta);
    armor[1] = getArmor(result.hit_state.theta + M_PI / 2, result.hit_state.z2, result.hit_state.r2, result.now_state.theta + M_PI / 2);
    armor[2] = getArmor(result.hit_state.theta + M_PI,     result.hit_state.z1, result.hit_state.r1, result.now_state.theta + M_PI);
    armor[3] = getArmor(result.hit_state.theta - M_PI / 2, result.hit_state.z2, result.hit_state.r2, result.now_state.theta - M_PI / 2);
  }
  getyawstart_time =spinning_target_status_.tracked_units.at(unit_id).header.stamp;
  rclcpp::Time each_yaw_time = spinning_target_status_.tracked_units.at(unit_id).header.stamp;  
  rclcpp::Time compare_time =spinning_target_status_.tracked_units.at(unit_id).header.stamp;
  constexpr int steps_num = 2;
  Eigen::Vector3d aim_position{}; 
  for (int step = 0; step < steps_num; ++step)
  { 
   const double now_2_hit = result.bullet_flight_time + shoot_params_.shoot_delay_time + shoot_params_.serial_delay_time;
   result.aim_armor_hit_state = updateSpinStatus(result.now_state, now_2_hit);
  }
  for (double  i =0.0 ;i< 1.0;i +=0.002)
  {
   result.aim_hit_predict_state = updateSpinStatus(result.aim_armor_hit_state,i);
   for (int armor_id = 0; armor_id < 4; ++armor_id)
   {
    double yaw;
    if(armor_id == 3)
    {
      yaw =result.aim_hit_predict_state.theta - M_PI / 2;
    }
    else 
    {
      yaw = result.aim_hit_predict_state.theta + armor_id * M_PI / 2;
    }
    if (yaw >= M_PI) 
    {
    yaw = yaw - 2*M_PI;
    }
    const auto& s = result.aim_hit_predict_state;
    aim_position.x() = s.center_x - armor[armor_id][3] * cos(yaw);
    aim_position.y() = s.center_y - armor[armor_id][3] * sin(yaw);
    aim_position.z() = armor[armor_id][2];
    const double horizontal_dist = std::sqrt(aim_position.x()*aim_position.x() + aim_position.y()*aim_position.y());
    double pitch;
      pitch = bullet_solve_->bulletCompensation(
        horizontal_dist, aim_position.z(), 0, shoot_params_.bullet_speed, result.bullet_flight_time);
    Eigen::Vector2d tarVec(result.aim_hit_predict_state.center_x, result.aim_hit_predict_state.center_y);
    Eigen::Vector2d armorVec(aim_position.x(), aim_position.y());
    armorVec = tarVec - armorVec;
    tarVec.normalize(), armorVec.normalize();
    const double rltA = acos(tarVec.dot(armorVec));
    //第一次限制
    if((rltA>= -M_PI/4 ) && (rltA <= M_PI/4))
    {
     double solving_speed = (-( aim_position.y() * (armor[armor_id][3] * sin(yaw)))-(aim_position.x() * (armor[armor_id][3] * cos(yaw)))) * result.aim_hit_predict_state.dtheta /((aim_position.x() * aim_position.x()) + (aim_position.y() * aim_position.y()));
     if(compare_id != armor_id)
     {
      next_armor_id ++;    //计算下一个装甲板的id
      compare_id = armor_id;
     }
     select_trajectory_armor.emplace_back(each_yaw_time,solving_speed, std::atan2(aim_position.y(), aim_position.x()),0.0,next_armor_id);
     select_pitch[unit_id].emplace_back(each_yaw_time,solving_speed,pitch,0.0,next_armor_id);
     if((rltA>= -M_PI/6 ) && (rltA <= M_PI/6)) //第二次限制用来储存轨迹规划所用的yaw
     {  
     trajectory_armor.emplace_back(each_yaw_time,solving_speed, std::atan2(aim_position.y(), aim_position.x()), 0.0,next_armor_id);
     }
    }
   }
    rclcpp::Duration duration(std::chrono::milliseconds(2));//每次增加2ms用来之后的更新调用
    each_yaw_time = each_yaw_time + duration;
  } 
 
 if(trajectory_armor.empty())
 {
   RCLCPP_ERROR(this->get_logger(), "trajectory_armor error");
   return ;
 }
 //如果ready_tr_yaw不为空就可以进行判断是跟随状态还是轨迹规划状态
  if(ready_tr_yaw[unit_id].size() != 0)
  {
  //在上一次的代码中找到当前时间对应的信息
  auto it_select = std::find_if(
    ready_tr_yaw[unit_id].begin(), 
    ready_tr_yaw[unit_id].end(), 
    [this](const auto& entry) {
        return entry.yaw_stamp.seconds() >= this->getyawstart_time.seconds();}); 
    //保护性处理防止崩溃
    //入如果当前是在轨迹规划处理的状态
    if((it_select)->next_armor_id  == -1)
    {
      if (it_select == ready_tr_yaw[unit_id].begin()) {
        RCLCPP_ERROR(this->get_logger(), "Invalid iterator ");
        return ; // 返回一个默认值
      }    
    //在当前时间轴下找到轨迹规划开始的时间
    auto it_start_first = std::find_if(
      ready_tr_yaw[unit_id].begin(), 
      ready_tr_yaw[unit_id].end(), 
      [&select_trajectory_armor](const auto& entry) {
          return entry.yaw_stamp.seconds()> select_trajectory_armor[0].yaw_stamp.seconds();});
       
    //找到轨迹规划结束的时间
    auto it_end_first = std::find_if(
      it_start_first, 
      ready_tr_yaw[unit_id].end(), 
      [this](const auto& entry) {
        return entry.yaw_stamp.seconds() >= this->compare_trtime;});
    //用来擦除trajectory_armor中与需要规划的轨迹重复的部分
    auto it_delete = std::find_if(
        trajectory_armor.begin(), 
        trajectory_armor.end(),
        [&it_end_first](const auto& entry) {
          return entry.yaw_stamp.seconds() >= it_end_first ->yaw_stamp.seconds();});
       
    size_t position_t = std::distance(trajectory_armor.begin(),  it_delete );//计算需要擦除的位置
    if(position_t >2)  //防止误计算不需要擦除的位置也可能是1
     {
      trajectory_armor.erase(trajectory_armor.begin(), it_delete);
      it_delete = std::find_if(
        trajectory_armor.begin(), 
        trajectory_armor.end(),
        [&it_end_first ](const auto& entry) {
          return entry.yaw_stamp.seconds() >= it_end_first ->yaw_stamp.seconds();});
     }
    //实时轨迹规划
    if(it_start_first == ready_tr_yaw[unit_id].begin())
    {
     RCLCPP_INFO(this->get_logger(), "Invalid  get_yaw");
     return ; // 返回一个默认值
    }

     TP instance(500);
     state(0) = (it_start_first-1)->yaw;
     state(1) = (it_end_first-1)->yaw;
     state(2) = (it_start_first-1)->yaw_rate;
     state(3) = (it_end_first-1)->yaw_rate;
     state(4) = (it_start_first-1)->yaw_accel;
     state(5) = 0.0;
     double first_trajectory_time = (it_end_first-1)->yaw_stamp.seconds()-(it_start_first-1)->yaw_stamp.seconds();
     instance.PlanTrajectory(state,first_trajectory_time);
     instance.MaxAccel();
     double max_yaw_accel = instance.GetMaxAccel();
    //更新轨迹规划计算出来的新曲线，储存到一个新的vector中用来拼接轨迹
    for (auto current_it = it_start_first-1; current_it < it_end_first; ++current_it) 
     {
      double yaw = instance.Update(current_it->yaw_stamp.seconds()-(it_start_first-1)->yaw_stamp.seconds());
      double accel = instance.GetAcceleration(current_it->yaw_stamp.seconds()-(it_start_first-1)->yaw_stamp.seconds());
      if(std::abs(max_yaw_accel) >= 20.0)
       {
         Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,current_it->yaw_rate,current_it->yaw,current_it->yaw_accel,-1);
       }
       else
       {
       Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,current_it->yaw_rate,yaw,accel,-1);
       }
     }
     
    //从拼接后的轨迹来进行计算下面两个else逻辑与此逻辑相同，仅在此段进行注释
    size_t position = std::distance(trajectory_armor.begin(), it_delete);  //计算位置
    rclcpp::Duration duration(std::chrono::milliseconds(2));   //减少2ms用来确保第一次的compare_time永远小于时间
    compare_time = compare_time - duration;
    for(size_t i=position;i<trajectory_armor.size()-1;i++)
     {
      if(position >=trajectory_armor.size()) break;
      const auto & data = trajectory_armor[i];
      const auto & data_next = trajectory_armor[i+1];
      if(trajectory_armor[i].yaw_stamp.seconds() <= compare_time.seconds()) //如果已经在轨迹规划的时间段则不继续进行规划
      {
        continue;
      }
      if(data.next_armor_id != data_next.next_armor_id)  //如果在trajectory_armor中id发生变化则意味着装甲板发生切换
      {
        TP instance(500);
        state(0) = trajectory_armor[i].yaw;
        state(1) = trajectory_armor[i+1].yaw;
        state(2) = trajectory_armor[i].yaw_rate;
        state(3) = trajectory_armor[i+1].yaw_rate;
        state(4) = 0.0;
        state(5) = 0.0;
        double t;
        for(size_t s= i+1;s<trajectory_armor.size()-1;s++) //计算即将被击打的装甲板的时间是否足够允许被击打
        { 
          if(s>=trajectory_armor.size()-1) break;
          if(trajectory_armor[s].next_armor_id !=trajectory_armor[s+1].next_armor_id )
          {
            t =(trajectory_armor[s].yaw_stamp.seconds()- trajectory_armor[i+1].yaw_stamp.seconds());
            break;
          }
        }
        double trajectory_time;
        trajectory_time = trajectory_armor[i+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
        instance.PlanTrajectory(state,trajectory_time);
        instance.MaxAccel();
        double max_accel = instance.GetMaxAccel();
        if ((max_accel <= 70.0) &&(t >=shoot_params_.stop_fire_time)) //打击四块装甲板，将他们的时间储存起来
        { 
          compare_time = trajectory_armor[i+2].yaw_stamp;
          tr_time_que.emplace_back(data.yaw_stamp,data_next.yaw_stamp);
        }
        else //打击两块装甲板或者更少的情况，计算逻辑与上面一样
        { 

          for(size_t j= i+1;j<trajectory_armor.size()-2;j++)
          { 
            if(j >=trajectory_armor.size()-3) break;
            if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
            { 
        
              state(1) = trajectory_armor[j+1].yaw;  //更新选定的目标的角速度和角度
              state(3) = trajectory_armor[j+1].yaw_rate;
              double t_predict;
              for(size_t k= j+1;k<trajectory_armor.size()-1;k++)
              { 
                if(k >=trajectory_armor.size()-2) break;
                if(trajectory_armor[k].next_armor_id !=trajectory_armor[k+1].next_armor_id )
                {
                  t_predict =trajectory_armor[k].yaw_stamp.seconds() - trajectory_armor[j+1].yaw_stamp.seconds();
                  break;
                }
              }
              double trajectory_time_double = trajectory_armor[j+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
              instance.PlanTrajectory(state,trajectory_time_double );
              instance.MaxAccel();
              double max_accel_double = instance.GetMaxAccel();
              if ((max_accel_double <= 70.0) &&(t_predict >=shoot_params_.stop_fire_time))
              { 
                compare_time = trajectory_armor[j+2].yaw_stamp;   
                //轨迹规划的截至时间用来确保后续一定不会进入轨迹规划
                tr_time_que.emplace_back(data.yaw_stamp,trajectory_armor[j+1].yaw_stamp);
                break;
              }
            }
          }
        }
      }
     }
     //第二步，利用找到的时间进行轨迹的拼接
     for (const auto& tr_time_pair : tr_time_que) 
     {
      //找到轨迹规划开始的时间
      auto start_it_second = std::find_if(
            select_trajectory_armor.begin(), 
            select_trajectory_armor.end(), 
            [&tr_time_pair](const auto& entry) {
                return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.first.seconds())<1e-6);});
      //找到轨迹规划结束的时间
      auto end_it_second = std::find_if(
            start_it_second, 
            select_trajectory_armor.end(), 
            [&tr_time_pair](const decltype(select_trajectory_armor)::value_type& entry) {
                return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.second.seconds())<1e-6);});
      //利用轨迹规划的时间找到轨迹
      TP instance(500);
      state(0) = start_it_second->yaw;
      state(1) = end_it_second->yaw;
      state(2) = start_it_second->yaw_rate;
      state(3) = end_it_second->yaw_rate;
      state(4) = 0.0;
      state(5) = 0.0;
      double trajectory_time = end_it_second->yaw_stamp.seconds() - start_it_second->yaw_stamp.seconds();
      instance.PlanTrajectory(state,trajectory_time);
      for (auto current_it = start_it_second+1; current_it < end_it_second; ++current_it) 
        {
        double yaw =instance.Update(current_it->yaw_stamp.seconds()-start_it_second->yaw_stamp.seconds());
        double rate = instance.GetVelocity(current_it->yaw_stamp.seconds()-start_it_second->yaw_stamp.seconds());
        double accel = instance.GetAcceleration(current_it->yaw_stamp.seconds()-start_it_second->yaw_stamp.seconds());
        auto it_find_repeat = std::find_if(
          trajectory_armor.begin(), 
          trajectory_armor.end(), 
          [&current_it](const GimbalInformation& entry) {
              return (std::abs(entry.yaw_stamp.seconds() - current_it->yaw_stamp.seconds())) < 1e-6;
          }
      );
      //对轨迹规划中替换与trajectory_armor中重复的部分进行替换
      if((it_find_repeat != trajectory_armor.end())&&( current_it != start_it_second))
        { 
          it_find_repeat->yaw_stamp =current_it->yaw_stamp;
          it_find_repeat-> yaw_rate=rate;
          it_find_repeat->yaw =yaw;
          it_find_repeat->yaw_accel =accel;
          it_find_repeat->next_armor_id =-1;
        }
        else
        {
        Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,rate,yaw,accel,-1);
        }
       }
     } 
     //第三步进行轨迹拼接
     std::merge(
      trajectory_armor.begin(), trajectory_armor.end(),
      Storage_splicing_yaw.begin(), Storage_splicing_yaw.end(),
      std::back_inserter(all_yaw[unit_id]),
      [](const GimbalInformation& a, const GimbalInformation& b) {
          return a.yaw_stamp < b.yaw_stamp;});
      //找到当前时刻的轨迹时间
      for (const auto& each_all_yaw :all_yaw[unit_id]) 
      {
        if((each_all_yaw.yaw_stamp.seconds() >=compare_trtime) && (each_all_yaw.next_armor_id != -1))
        {
          compare_trtime = each_all_yaw.yaw_stamp.seconds();
          break;
        }
      }
    }
    else //轨迹规划中跟踪的时间
     {
      rclcpp::Duration duration(std::chrono::milliseconds(2));
      compare_time = compare_time - duration;
      for(size_t i=0;i<trajectory_armor.size()-1;i++)
      { 
      if(trajectory_armor[i].yaw_stamp.seconds() <= compare_time.seconds())
        {
          continue;
        }
      if(trajectory_armor[i].next_armor_id != trajectory_armor[i+1].next_armor_id)
        {
          TP instance(500);
          state(0) = trajectory_armor[i].yaw;
          state(1) = trajectory_armor[i+1].yaw;                                           
          state(2) = trajectory_armor[i].yaw_rate;
          state(3) = trajectory_armor[i+1].yaw_rate;
          state(4) = 0.0;
          state(5) = 0.0;
          double t;
          for(size_t j= i+1;j<trajectory_armor.size()-1;j++)
          {
            if(j >=trajectory_armor.size()-1) break;
          if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
            {
              t =(trajectory_armor[j].yaw_stamp - trajectory_armor[i+1].yaw_stamp).seconds();
              break;
            }
          }
          double trajectory_time;
          trajectory_time = trajectory_armor[i+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
          instance.PlanTrajectory(state,trajectory_time);
          instance.MaxAccel();
          double max_accel = instance.GetMaxAccel();
          if ((max_accel <= 70.0) &&(t >=shoot_params_.stop_fire_time))
          {
            compare_time = trajectory_armor[i+2].yaw_stamp;
            tr_time_que.emplace_back(trajectory_armor[i].yaw_stamp,trajectory_armor[i+1].yaw_stamp);
          }
          else
          {
            for(size_t j= i+1;j<trajectory_armor.size()-2;j++)
            {
              if(j >=trajectory_armor.size()-2) break;
              if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
              {
              state(1) = trajectory_armor[j+1].yaw;
              state(3) = trajectory_armor[j+1].yaw_rate;
              double t_predict;
              for(size_t k= j+1;k<trajectory_armor.size()-1;k++) 
              {
                if(k >=trajectory_armor.size()-1) break;
                if(trajectory_armor[k].next_armor_id !=trajectory_armor[k+1].next_armor_id )
                {
                t_predict =trajectory_armor[k].yaw_stamp.seconds() - trajectory_armor[j+1].yaw_stamp.seconds();
                break;
                }
              }
              double trajectory_time_double = trajectory_armor[j+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
              instance.PlanTrajectory(state,trajectory_time_double );
              instance.MaxAccel();
              double max_accel_double = instance.GetMaxAccel();
              if ((max_accel_double <= 70.0) &&(t_predict >=shoot_params_.stop_fire_time))
              { 
              compare_time = trajectory_armor[j+2].yaw_stamp; 
              tr_time_que.emplace_back(trajectory_armor[i].yaw_stamp,trajectory_armor[j+1].yaw_stamp);
              break;
              }
              }
            }
          }
        }
      }
   // 第二步找到轨迹
      for (const auto& tr_time_pair : tr_time_que) 
      {
        auto start_it = std::find_if(
              select_trajectory_armor.begin(), 
              select_trajectory_armor.end(), 
              [&tr_time_pair](const auto& entry) {
                  return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.first.seconds())<1e-6);
              }
          );
        auto end_it = std::find_if(
              start_it, 
              select_trajectory_armor.end(), 
              [&tr_time_pair](const auto& entry) {
                  return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.second.seconds())<1e-6);
              }
          );
        TP instance(500);
        state(0) = start_it->yaw;
        state(1) = end_it->yaw;
        state(2) = start_it->yaw_rate;
        state(3) = end_it->yaw_rate;
        state(4) = 0.0;
        state(5) = 0.0;
        double trajectory_time = end_it->yaw_stamp.seconds() - start_it->yaw_stamp.seconds();
        instance.PlanTrajectory(state,trajectory_time);
        instance.MaxAccel();
        for (auto current_it = start_it+1; current_it < end_it; ++current_it) 
        {
          double yaw =instance.Update(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
          double rate = instance.GetVelocity(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
          double accel = instance.GetAcceleration(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
          auto it_find_repeat = std::find_if(
            trajectory_armor.begin(), 
            trajectory_armor.end(), 
            [&current_it](const GimbalInformation& entry) {
                return (std::abs(entry.yaw_stamp.seconds() - current_it->yaw_stamp.seconds())) < 1e-6;
            }
        );
          if((it_find_repeat != trajectory_armor.end())&&( current_it != start_it))
          { 
            it_find_repeat-> yaw_rate=rate;
            it_find_repeat->yaw =yaw;
            it_find_repeat->yaw_accel =accel;
            it_find_repeat->next_armor_id =-1;
          }
          else
          {
          Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,rate,yaw,accel,-1);
          }
        }
      }
       //   第三步拼接
      std::merge(
           trajectory_armor.begin(), trajectory_armor.end(),
           Storage_splicing_yaw.begin(), Storage_splicing_yaw.end(),
           std::back_inserter(all_yaw[unit_id]),
           [](const GimbalInformation& a, const GimbalInformation& b) {
               return a.yaw_stamp < b.yaw_stamp;});
      auto it_compare= std::find_if(
        all_yaw[unit_id].begin(), 
        all_yaw[unit_id].end(), 
        [](const auto& entry) {
            return (entry.next_armor_id >= 1);});
      compare_trtime = it_compare->yaw_stamp.seconds();
     }
  }
  else 
  {
  rclcpp::Duration duration(std::chrono::milliseconds(2));
  compare_time = compare_time - duration;
  for(size_t i=0;i<trajectory_armor.size()-1;i++)
  { 
  if(trajectory_armor[i].yaw_stamp.seconds() <= compare_time.seconds())
    {
      continue;
    }
  if(trajectory_armor[i].next_armor_id != trajectory_armor[i+1].next_armor_id)
    {
      TP instance(500);
      state(0) = trajectory_armor[i].yaw;
      state(1) = trajectory_armor[i+1].yaw;                                           
      state(2) = trajectory_armor[i].yaw_rate;
      state(3) = trajectory_armor[i+1].yaw_rate;
      state(4) = 0.0;
      state(5) = 0.0;
      double t;
      for(size_t j= i+1;j<trajectory_armor.size()-1;j++)
      {
        if(j >=trajectory_armor.size()-1) break;
      if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
        {
          t =trajectory_armor[j].yaw_stamp.seconds() - trajectory_armor[i+1].yaw_stamp.seconds();
          break;
        }
      }
      double trajectory_time;
      trajectory_time = trajectory_armor[i+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
      instance.PlanTrajectory(state,trajectory_time);
      instance.MaxAccel();
      double max_accel = instance.GetMaxAccel();
      if ((max_accel <= 70.0) &&(t >=shoot_params_.stop_fire_time))
      {
        compare_time = trajectory_armor[i+2].yaw_stamp;
        tr_time_que.emplace_back(trajectory_armor[i].yaw_stamp,trajectory_armor[i+1].yaw_stamp);
      }
      else
      {
        for(size_t j= i+1;j<trajectory_armor.size()-2;j++)
        {
          if(j >=trajectory_armor.size()-2) break;
          if(trajectory_armor[j].next_armor_id !=trajectory_armor[j+1].next_armor_id )
          {
          state(1) = trajectory_armor[j+1].yaw;
          state(3) = trajectory_armor[j+1].yaw_rate;
          double t_predict;
          for(size_t k= j+1;k<trajectory_armor.size()-1;k++) 
          { 
            if(k >=trajectory_armor.size()-1) break;
            if(trajectory_armor[k].next_armor_id !=trajectory_armor[k+1].next_armor_id )
            {
            t_predict =trajectory_armor[k].yaw_stamp.seconds() - trajectory_armor[j+1].yaw_stamp.seconds();
            break;
            }
          }
          double trajectory_time_double = trajectory_armor[j+1].yaw_stamp.seconds()-trajectory_armor[i].yaw_stamp.seconds();
          instance.PlanTrajectory(state,trajectory_time_double );
          instance.MaxAccel();
          double max_accel_double = instance.GetMaxAccel();
          if ((max_accel_double <= 70.0) &&(t_predict >=shoot_params_.stop_fire_time))
          { 
          compare_time = trajectory_armor[j+2].yaw_stamp; 
          tr_time_que.emplace_back(trajectory_armor[i].yaw_stamp,trajectory_armor[j+1].yaw_stamp);
          break;
          }
          }
        }
      }
    }
  }
// 第二步找到轨迹
  for (const auto& tr_time_pair : tr_time_que) 
  {
    auto start_it = std::find_if(
          select_trajectory_armor.begin(), 
          select_trajectory_armor.end(), 
          [&tr_time_pair](const auto& entry) {
              return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.first.seconds())<1e-6);
          }
      );
    auto end_it = std::find_if(
          start_it, 
          select_trajectory_armor.end(), 
          [&tr_time_pair](const auto& entry) {
              return (std::abs(entry.yaw_stamp.seconds() -tr_time_pair.second.seconds())<1e-6);
          }
      );
    TP instance(500);
    state(0) = start_it->yaw;
    state(1) = end_it->yaw;
    state(2) = start_it->yaw_rate;
    state(3) = end_it->yaw_rate;
    state(4) = 0.0;
    state(5) = 0.0;
    double trajectory_time = end_it->yaw_stamp.seconds() - start_it->yaw_stamp.seconds();
    instance.PlanTrajectory(state,trajectory_time);
    instance.MaxAccel();
    for (auto current_it = start_it+1; current_it < end_it; ++current_it) 
    {
      double yaw =instance.Update(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
      double rate = instance.GetVelocity(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
      double accel = instance.GetAcceleration(current_it->yaw_stamp.seconds()-start_it->yaw_stamp.seconds());
      auto it_find_repeat = std::find_if(
        trajectory_armor.begin(), 
        trajectory_armor.end(), 
        [&current_it](const auto& entry) {
            return (std::abs(entry.yaw_stamp.seconds() - current_it->yaw_stamp.seconds())) < 1e-6;
        }
    );
      if((it_find_repeat != trajectory_armor.end())&&( current_it != start_it))
      { 
        it_find_repeat-> yaw_rate=rate;
        it_find_repeat->yaw =yaw;
        it_find_repeat->yaw_accel =accel;
        it_find_repeat->next_armor_id =-1;
      }
      else
      {
      Storage_splicing_yaw.emplace_back(current_it->yaw_stamp,rate,yaw,accel,-1);
      }
    }
  }
    //   第三步拼接
  std::merge(
        trajectory_armor.begin(), trajectory_armor.end(),
        Storage_splicing_yaw.begin(), Storage_splicing_yaw.end(),
        std::back_inserter(all_yaw[unit_id]),
        [](const GimbalInformation& a, const GimbalInformation& b) {
            return a.yaw_stamp < b.yaw_stamp;});
  auto it_compare= std::find_if(
    all_yaw[unit_id].begin(), 
    all_yaw[unit_id].end(), 
    [](const auto& entry) {
        return (entry.next_armor_id >= 1);});
    compare_trtime= it_compare->yaw_stamp.seconds();
  }
  ready_tr_yaw[unit_id].clear();
  ready_tr_yaw[unit_id].reserve(1000);

  for(size_t i=0;i<all_yaw[unit_id].size();i++)
  { 
   double rate;
   if(i != 0)
   {
   rate = (all_yaw[unit_id][i].yaw -all_yaw[unit_id][i-1].yaw) / (all_yaw[unit_id][i].yaw_stamp.seconds() -all_yaw[unit_id][i-1].yaw_stamp.seconds());
   }
   else
   {
   rate = (all_yaw[unit_id][i+1].yaw -all_yaw[unit_id][i].yaw) / (all_yaw[unit_id][i+1].yaw_stamp.seconds() -all_yaw[unit_id][i].yaw_stamp.seconds());
   }
   ready_tr_yaw[unit_id].emplace_back(all_yaw[unit_id][i].yaw_stamp,rate,all_yaw[unit_id][i].yaw,all_yaw[unit_id][i].yaw_accel,all_yaw[unit_id][i].next_armor_id);

  }
  } 
}
}

Polynomial::Polynomial(std::vector<std::pair<double, int>> coeff_deg) : foundRoots(false)
{
    int last_deg = 0;
    std::sort(coeff_deg.begin(), coeff_deg.end(), [](const auto &a, const auto &b)
              { return a.second < b.second; });
    for (const auto &term : coeff_deg)
    {
        double coeff = term.first;
        int deg = term.second;
        for (int i = last_deg; i < deg; i++)
        {
            Coeff_Deg.push_back({0.0, i});
        }
        Coeff_Deg.push_back({coeff, deg});
        last_deg = deg + 1;
    }
}

Polynomial::Polynomial(double coeff, int deg) : foundRoots(false)
{
    for (int i = 0; i < deg; i++)
    {
        Coeff_Deg.push_back({0.0, i});
    }
    Coeff_Deg.push_back({coeff, deg});
}

Polynomial Polynomial::derivative() const
{
    std::vector<std::pair<double, int>> new_coeff_deg;

    if (Coeff_Deg.empty())
        return Polynomial(0.0, 0);

    for (const auto &coeff_deg : Coeff_Deg)
    {
        if (coeff_deg.second > 0)
        {
            double new_coeff = coeff_deg.first * coeff_deg.second;
            new_coeff_deg.emplace_back(new_coeff, coeff_deg.second - 1);
        }
    }
    return Polynomial(new_coeff_deg);
}

void Polynomial::laguer(double &x, int *its)
{
    int m = Coeff_Deg.back().second;
    int iter;
    double err, abx, abp, abm;
    double b, d, f, g, h, sq, gp, gm, g2, dx, x1;
    static double frac[] = {0.1, 0.5, 0.25, 0.75, 0.13, 0.38, 0.62, 0.88, 1.0};

    for (iter = 1; iter < MAXIT; iter++)
    {
        *its = iter;
        b = Coeff_Deg[m].first;
        err = std::abs(b);
        d = f = 0.0;
        abx = std::abs(x);
        for (int j = m - 1; j >= 0; j--)
        {
            f = x * f + d;
            d = x * d + b;
            b = x * b + Coeff_Deg[j].first;
            err = std::abs(b) + abx * err;
        }
        err *= EPSS;
        if (std::abs(b) <= err)
            return;
        g = d / b;
        g2 = g * g;
        h = g2 - 2.0 * (f / b);
        sq = std::sqrt(std::abs((m - 1) * (m * h - g2)));
        gp = g + sq;
        gm = g - sq;
        abp = std::abs(gp);
        abm = std::abs(gm);
        if (abp < abm)
            gp = gm;
        dx = (gp != 0.0) ? (double)m / gp : std::exp(std::log(1 + abx));
        x1 = x - dx;
        if (x == x1)
            return;
        if (iter % MT)
            x = x1;
        else
            x -= dx * frac[iter / MT];
    }
    roots.push_back(x);
    throw x;
}

Polynomial Polynomial::horner(double x)
{
    int degree = Coeff_Deg.back().second;
    std::vector<std::pair<double, int>> new_coeff_deg;
    double remainder = Coeff_Deg[degree].first;
    for (int i = degree - 1; i >= 0; i--)
    {
        new_coeff_deg.emplace_back(remainder, i);
        remainder = remainder * x + Coeff_Deg[i].first;
    }
    return Polynomial(new_coeff_deg);
}

void Polynomial::findRoots()
{
    Polynomial solver = *this;
    if (foundRoots)
        return;

    int degree = Coeff_Deg.back().second;
    if (degree == 0)
    {
        roots.push_back(0.0);
    }
    else if (degree == 1)
    {
        roots.push_back(-Coeff_Deg[0].first / Coeff_Deg[1].first);
    }
    else if(degree == 2)
    {
        double a = Coeff_Deg[2].first;
        double b = Coeff_Deg[1].first;
        double c = Coeff_Deg[0].first;
        double discriminant = b * b - 4 * a * c;
        if (discriminant > 0)
        {
            roots.push_back((-b + std::sqrt(discriminant)) / (2 * a));
            roots.push_back((-b - std::sqrt(discriminant)) / (2 * a));
        }
    }
    else
    {
        for (int i = 0; i < degree; i++)
        {
            int its = 0;
            double root = 1.0;
            solver.laguer(root, &its);
            roots.push_back(root);
            solver = solver.horner(root);
        }
    }
    foundRoots = true;
}

TP::TP(double _planFrequency)
    : coeffs(0.0, 0), currentTime(0), currentValue(0), referenceValue(0), planFrequency(_planFrequency) {}

void TP::PlanTrajectory(Eigen::Vector<double, 6> _state, double dt)
{
    std::vector<std::pair<double, int>> coeff_deg;
    currentTime = 0.0;
    referenceValue = _state(1);

    double dt2 = dt * dt;
    double dt3 = dt2 * dt;
    double dt4 = dt3 * dt;
    double dt5 = dt4 * dt;

    Eigen::Matrix<double, 6, 1> Coeffs = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> Theta = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 6> M = Eigen::Matrix<double, 6, 6>::Zero();
    Theta << _state(0), _state(1), _state(2), _state(3), _state(4), _state(5);
    M << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0,
         1.0, dt, dt2, dt3, dt4, dt5,
         0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
         0.0, 1.0, 2.0 * dt, 3.0 * dt2, 4.0 * dt3, 5.0 * dt4,
         0.0, 0.0, 2.0, 0.0, 0.0, 0.0,
         0.0, 0.0, 2.0, 6.0 * dt, 12.0 * dt2, 20.0 * dt3;

    Coeffs = M.inverse() * Theta;
    for (int i = 0; i < 6; i++)
    {
        coeff_deg.emplace_back(Coeffs(i), i);
    }
    coeffs = Polynomial(coeff_deg);
}

double TP::Update(double time)
{
    currentValue = coeffs.value(time);
    return currentValue;
}

double TP::GetValue()
{
    return coeffs.value(currentTime);
}

double TP::GetVelocity(double time)
{
    try
    {
        Polynomial derivative_poly = coeffs.derivative();
        return derivative_poly.value(time);
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error in TP::GetVelocity: " << e.what() << std::endl;
        return 0.0;
    }
}

double TP::GetAcceleration(double time)
{
    return coeffs.derivative().derivative().value(time);
}

void TP::MaxAccel()
{
    Polynomial Accel = coeffs.derivative().derivative();
    Polynomial dAccel = Accel.derivative();
    dAccel.findRoots();
    if (dAccel.roots.size() >= 2)
    {
        maxAccel = std::max(Accel.value(dAccel.roots[0]), Accel.value(dAccel.roots[1]));
    }
}

double TP::GetMaxAccel()
{
    return maxAccel;
}
