//
// Created by ZJZ0 on 2024/3/14.
//

#ifndef SENTRY_AUTOSYSTEM_BULLETSOLVE_HPP
#define SENTRY_AUTOSYSTEM_BULLETSOLVE_HPP

#include "fire_control_package/nkd_tree.hpp"

using namespace NKDTREE;

class Ballistic
{
private:
Scalar x, y, vx, vy;
void ballistic_equations
  (
    const Scalar t, const Scalar v0, const Scalar g,
    const Scalar b1, const Scalar b2,
    const Scalar c1, const Scalar c2, const Scalar c3, const Scalar c4
  )
{
  //弹道模型，由mathematica解算
  x = c2 + std::log(b1*t-c1) / b1;
  y = c4 + std::log(cos(sqrt(b2*g)*(t-c3))) / b2;
  vx = 1/(b1*t-c1);
  vy = -sqrt(g)*tan(sqrt(b2*g)*t-sqrt(b2*g)*c3) / sqrt(b2);
}

const double v0 = 30;
const double g = 9.8;
const double b1 = 1e-4 / 0.003; //待调整,这里的b1其实是包含了m的，也就是说b1是除m后的结果,b2同理
const double b2 = 1e-5 / 0.003; //待调整
// const double m = 0.03; 这里包含在b1,b2中了

const double dt = 0.001;
const double dpitch = 0.05;

const double startT = 0.0;
const double endT = 1.0;
const double startPitch = -25;
const double endPitch = 25;
const double timeOFFSET = 0.05;

const double v0sq = v0*v0;
const double v0fourth = v0sq*v0sq;
const double gsq = g*g;

std::unique_ptr<KDTree> kdtree;
// compute the time in parabola
double getPerhaps(const Vec2& pos)
{
  const Scalar x = pos.x();
  const Scalar y = pos.y();
  return 1.414 * sqrt(v0sq/gsq - y/g - sqrt(v0fourth-gsq*x*x-2*g*v0sq*y)/gsq)
         - timeOFFSET; // an offset of time
}

public:
Ballistic()
{
  const int tSize = round((endT-startT)/dt)+1;
  const int pSize = round((endPitch-startPitch)/dpitch)+1;
  std::vector<std::vector<KDPoint>> points(tSize);
  for(int i=0;i<=tSize;i++)
  {
    points[i].resize(pSize);
  }
  std::vector<Scalar> ts(tSize);
  for(int t=0;t<tSize;t++)
  {
    double nowt = t*dt+startT;
    ts[t] = nowt;
    for(int p=0;p<pSize;p++)
    {
      double nowp = p*dpitch+startPitch;
      double vx0 = v0*std::cos(nowp*M_PI/180);
      double vy0 = v0*std::sin(nowp*M_PI/180);
      double c1 = -1 / vx0;
      double c2 = -log(1 / vx0) / b1;
      double c3 = (-1 / sqrt(b2*g)) * atan(-sqrt(b2/g)*vy0);
      double c4 = -log(cos(sqrt(b2*g)*(-c3))) / b2;
      ballistic_equations(nowt, v0, g, b1, b2, c1, c2, c3, c4);
      points[t][p].t = nowt;
      points[t][p].pitch = nowp;
      points[t][p].x = x;
      points[t][p].y = y;
      points[t][p].dx_dt = vx;
      points[t][p].dy_dt = vy;
    }
  }

  kdtree.reset(new KDTree(dpitch, dt, startPitch, endPitch, startT, endT));

  kdtree->init(points, ts);
}
void query
  (
    const Eigen::Vector3d &p, const Eigen::Vector3d &v,
    double& out_yaw, double &out_pitch
  )
{
  auto t1 = std::chrono::high_resolution_clock::now();

  static const double tStep = 0.05;
  static const double tS = 0;
  static const double tG = 0.7+1e-5;
  static const size_t ttSize = round((tG-tS)/tStep) + 1;
  static std::vector<Vec2>    ps(ttSize);
  static std::vector<Scalar>  ts(ttSize);
  static Scalar temp;
  static Eigen::Vector3d nowp;
  static Vec2 posmean;
  posmean = Vec2(0, 0);
  for(size_t i=0;i<ttSize;i++)
  {
    temp = i*tStep+tS;
    ts[i] = temp;
    nowp = p+v*temp;
    ps[i].y() = nowp.z();
    nowp.z() = 0;
    ps[i].x() = nowp.norm();
    posmean += ps[i];
  }
  posmean /= ttSize;
  auto res = kdtree->query(ps, ts, getPerhaps(posmean));
  double flightT = res.t;
  nowp = p+v*flightT;
  double yaw = atan2(nowp.y(), nowp.x());

  auto t2 = std::chrono::high_resolution_clock::now();

  Eigen::Vector3d bulPos;
  bulPos.z() = res.y;
  bulPos.x() = res.x * cos(yaw);
  bulPos.y() = res.x * sin(yaw);
  printf("flightT %.4f\n", flightT);
  printf("yaw %.2f\n", yaw/M_PI*180);
  printf("pitch %.2f\n", res.pitch);
  printf("tarpos %.4f %.4f %.4f\n", nowp.x(), nowp.y(), nowp.z());
  printf("bulpos %.4f %.4f %.4f\n", bulPos.x(), bulPos.y(), bulPos.z());
  printf("dis %.6f\n", (bulPos-nowp).norm());
  printf("cost time %.4f\n", (t2-t1).count()/1e6);
  printf("dx_dt %.5f dy_dt %.5f\n", res.dx_dt, res.dy_dt);

  out_yaw = yaw;
  out_pitch = res.pitch;
}
void query
  (
    const std::vector<Eigen::Vector3d> &tarpos,
    const std::vector<double> &ts,
    double& out_yaw, double &out_pitch
  )
{
  size_t ttSize = tarpos.size();
  assert(ts[0] >= 0);
  assert(ttSize >= 2);
  for(size_t i=0;i<ttSize;i++)
    assert(ts[i] < ts[i+1]);
  assert(ts.size() == tarpos.size());

  static std::vector<Vec2> ps(1e4);
  static Scalar temp;
  static Eigen::Vector3d nowp;
  static Vec2 posmean;

  auto t1 = std::chrono::high_resolution_clock::now();
  posmean = Vec2(0, 0);
  ps.resize(ttSize);
  for(size_t i=0;i<ttSize;i++)
  {
    ps[i].y() = tarpos[i].z();
    ps[i].x() = sqrt(tarpos[i].y()*tarpos[i].y() + tarpos[i].x()*tarpos[i].x());
    posmean += ps[i];
  }
  posmean /= ttSize;
  auto res = kdtree->query(ps, ts, getPerhaps(posmean));
  double flightT = res.t;
  int idx = 0;
  while(ts[idx] < flightT) ++idx;
  nowp = tarpos[idx]+(tarpos[idx+1]-tarpos[idx])/(ts[idx+1]-ts[idx])*(flightT-ts[idx]);
  double yaw = atan2(nowp.y(), nowp.x());

  auto t2 = std::chrono::high_resolution_clock::now();

  Eigen::Vector3d bulPos;
  bulPos.z() = res.y;
  bulPos.x() = res.x * cos(yaw);
  bulPos.y() = res.x * sin(yaw);
  printf("flightT %.4f\n", flightT);
  printf("yaw %.2f\n", yaw/M_PI*180);
  printf("pitch %.2f\n", res.pitch);
  printf("tarpos %.4f %.4f %.4f\n", nowp.x(), nowp.y(), nowp.z());
  printf("bulpos %.4f %.4f %.4f\n", bulPos.x(), bulPos.y(), bulPos.z());
  printf("dis %.6f\n", (bulPos-nowp).norm());
  printf("cost time %.4f\n", (t2-t1).count()/1e6);
  printf("dx_dt %.5f dy_dt %.5f\n", res.dx_dt, res.dy_dt);


  out_yaw = yaw;
  out_pitch = res.pitch;
}
};

#endif //SENTRY_AUTOSYSTEM_BULLETSOLVE_HPP
