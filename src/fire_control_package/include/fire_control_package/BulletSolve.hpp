//
// Created by ZJZ0 on 2024/3/14.
//

#ifndef SENTRY_AUTOSYSTEM_BULLETSOLVE_HPP
#define SENTRY_AUTOSYSTEM_BULLETSOLVE_HPP

#include <vector>
#include <cstdio>
#include <stack>
#include <functional>
#include <algorithm>
#include <cmath>
#include <deque>
#include <Eigen/Core>
#include <queue>
#include <iostream>
#include <cstdio>
#include <fstream>
#include <filesystem>
namespace fs = std::filesystem; // for brevity

namespace BulletSolve
{

inline double radian(const double x)
{
  return x/180.0*M_PI;
}
inline double degree(const double x)
{
  return x/M_PI*180.0;
}
inline double inter(const double from, const double to, const double rate)
{
  return to*rate + from*(1-rate);
}

struct BallResult
{
  // inputs
  double t, pitch;
  double b1, b2;
  double v0, g;

  // outputs
  double x, y;
  double r, theta;

  // derivatives
  double dx_dp, dy_dp;
  double dx_dt, dy_dt;
  double dx_dv0, dy_dv0;
  double dx_db1, dy_db1;
  double dx_db2, dy_db2;

  double dr_dt, dth_dt;
  double dr_dp, dth_dp;
}__attribute__((packed));

struct GenResult
{
  // inputs
  double t, theta;

  // outputs
  double pitch, r;

  //derivatives
  double dp_dt, dr_dt;
  double dp_dth, dr_dth;
}__attribute__((packed));

struct Param
{
  double b1         =   1e-5 / 0.003;
  double b2         =   1e-6 / 0.003;
  double v0         =   30.0;
  double g          =   9.798;

  double dpitch     =   radian(0.05);
  double startPitch =   radian(-40);
  double endPitch   =   radian(70);
  double dt         =   0.0005;
  double startT     =   0;
  double endT       =   1.2;

  double dtheta         =   radian(0.05);
  double startTheta     =   radian(-45);
  double endTheta       =   radian(50);

  int pSize = (int)round((endPitch-startPitch)/dpitch)+1;
  int tSize = (int)round((endT-startT)/dt)+1;
  int thSize = (int)round((endTheta-startTheta)/dtheta)+1;
}__attribute__((packed));

const Param SMALL_PARAM()
{
  Param p;
  p.b1         =   0.0196;
  p.b2         =   0.0196 - 1.4e-3;
  p.v0         =   29;
  p.g          =   9.798;

  p.dpitch     =   radian(0.025);
  p.startPitch =   radian(-50);
  p.endPitch   =   radian(70);
  p.dt         =   0.0005;
  p.startT     =   0;
  p.endT       =   1.2;

  p.dtheta         =   radian(0.05);
  p.startTheta     =   radian(-45);
  p.endTheta       =   radian(50);

  p.pSize = (int)round((p.endPitch-p.startPitch)/p.dpitch)+1;
  p.tSize = (int)round((p.endT-p.startT)/p.dt)+1;
  p.thSize = (int)round((p.endTheta-p.startTheta)/p.dtheta)+1;
  return p;
}

const Param BIG_PARAM()
{
  Param p;
  p.b1         =   0.009342;
  p.b2         =   0.009342 - (1.2e-3);
  p.v0         =   16.0;
  p.g          =   9.798;

  p.dpitch     =   radian(0.05);
  p.startPitch =   radian(-40);
  p.endPitch   =   radian(70);
  p.dt         =   0.0005;
  p.startT     =   0;
  p.endT       =   1.5;

  p.dtheta         =   radian(0.05);
  p.startTheta     =   radian(-45);
  p.endTheta       =   radian(50);

  p.pSize = (int)round((p.endPitch-p.startPitch)/p.dpitch)+1;
  p.tSize = (int)round((p.endT-p.startT)/p.dt)+1;
  p.thSize = (int)round((p.endTheta-p.startTheta)/p.dtheta)+1;
  return p;
}

BallResult BallCalc
  (
    const double b1, const double b2,
    const double v0, const double g,
    const double t, const double pitch
  )
{
  assert(t > 0); // avoid theta=atan() error
#define ln std::log
  double vx0 = v0*cos(pitch);
  double vy0 = v0*sin(pitch);
  double c1 = -1 / vx0;
  double c2 = ln(vx0) / b1;
  double c3 = atan(sqrt(b2/g)*vy0) / sqrt(b2*g);
  assert(cos(sqrt(b2*g)*c3) > 0);
  double c4 = -ln(cos(sqrt(b2*g)*c3)) / b2;

  BallResult res;
  //弹道模型，由mathematica解算
  res.x = c2 + ln(b1*t-c1) / b1;
  res.y = c4 + ln( cos(sqrt(b2*g)*(t-c3)) )/b2;
  res.dx_dt = 1/(b1*t-c1);
  res.dy_dt = -sqrt(g/b2) * tan(sqrt(b2*g)*(t-c3));
  res.t = t, res.pitch = pitch;
  res.b1 = b1, res.b2 = b2, res.v0 = v0, res.g = g;

  res.r = sqrt(res.x*res.x + res.y*res.y);
  res.theta = atan(res.y/(res.x+1e-7));
  res.dr_dt = (res.dx_dt+res.dy_dt) / res.r;
  res.dth_dt = (res.dy_dt*res.x - res.y*res.dx_dt)/(res.r*res.r);

  // TODO
  // res.dx_dp, res.dy_dp;
  // res.dr_dp = (res.dx_dp+res.dy_dp) / res.r;
  // res.dth_dp = (res.dy_dp*res.x - res.y*res.dx_dp)/(res.r*res.r);
  return res;
}

// pre generate datas
void generate(const std::string &filepath)
{
  const Param param = SMALL_PARAM();

  std::vector<std::vector<GenResult>> gens(param.thSize);
  gens.size();
  for(int i=0;i<param.thSize;i++)
  {
    double theta = param.startTheta+i*param.dtheta;
    GenResult res;
    res.pitch = theta;
    res.r = 0;
    res.t=0, res.theta=theta;
    res.dp_dt=1e-5, res.dr_dt=param.v0,
    res.dp_dth=1, res.dr_dth=0;
    gens[i].push_back(res);
  }

  std::vector<BallResult> genneed(param.pSize);
  for(int i=1;i<param.tSize;i++) // starting from i=0 will cause atan() error.
  {
    double nowt = param.startT+i*param.dt;
    double minTheta = 10, maxTheta = -10;
    for(int j=0;j<param.pSize;j++)
    {
      double nowp = param.startPitch+j*param.dpitch;
      genneed[j] = BallCalc(param.b1, param.b2, param.v0, param.g, nowt, nowp);

      minTheta = std::min(minTheta, genneed[j].theta);
      maxTheta = std::max(maxTheta, genneed[j].theta);
    }
    for(int j=1;j<param.pSize;j++)
    {
      assert(genneed[j-1].theta <= genneed[j].theta);
    }

    if(i%50==0)
    {
      printf("nowt %.4f minTh %.2f maxTh %.2f\n",
             nowt, degree(minTheta), degree(maxTheta));
    }

    int minTidx = (int)ceil((minTheta-param.startTheta)/param.dtheta);
    int maxTidx = (int)floor((maxTheta-param.startTheta)/param.dtheta);
    minTidx = std::max(0, minTidx);
    maxTidx = std::min(param.thSize-1, maxTidx);
    int nowidx = 0;
    for(int j=minTidx;j<=maxTidx;j++)
    {
      double nowth = param.startTheta+j*param.dtheta;
      while(nowidx<param.pSize && genneed[nowidx].theta<=nowth) nowidx++;
      assert(nowidx!=0);
      assert(genneed[nowidx-1].theta<=nowth && nowth<=genneed[nowidx].theta);

      double rate = (nowth - genneed[nowidx-1].theta)
                    / (genneed[nowidx].theta - genneed[nowidx-1].theta);
      auto &pre = genneed[nowidx-1];
      auto &nex = genneed[nowidx];


      GenResult res;
      res.t=nowt, res.theta=nowth;
      res.pitch = inter(pre.pitch, nex.pitch, rate);
      res.r = inter(pre.r, nex.r, rate);
      res.dr_dt=inter(pre.dr_dt, nex.dr_dt, rate);
      // TODO
      // res.dp_dt=inter(pre.dr_dt/pre.dr_dp, nex.dr_dt/nex.dr_dp);
      // res.dr_dth=inter(pre.dr_dt/pre.dth_dt, nex.dr_dt/nex.dth_dt);
      // res.dp_dth=inter(1/pre.dth_dp, 1/nex.dth_dp);
      gens[j].push_back(res);
    }
  }

  for(int i=0;i<param.thSize;i++)
  {
    assert(gens[i].size() == param.tSize);
    for(int j=1;j<param.tSize;j++)
    {
      // if(gens[i][j].pitch < gens[i][j-1].pitch)
      // {
      //   double theta = param.startTheta+i*param.dtheta;
      //   double time = param.startT+j*param.dt;
      //   printf("WARING  Pitch Decrease    theta %.4f time %.4f p1 %.4f p2 %.4f decrease %.9lf\n",
      //   degree(theta), time, degree(gens[i][j-1].pitch),
      //   degree(gens[i][j].pitch),
      //   degree(gens[i][j].pitch)-degree(gens[i][j-1].pitch));
      // }
      if(gens[i][j].r < gens[i][j-1].r)
      {
        double theta = param.startTheta+i*param.dtheta;
        double time = param.startT+j*param.dt;
        char ss[1000];
        sprintf(ss, "BulletSolve::generate: WARING  Range Decrease \
            theta %.4f time %.4f r1 %.4f r2 %.4f decrease %.9lf\n",
                degree(theta), time, gens[i][j-1].r, gens[i][j].r,
                gens[i][j].r-gens[i][j-1].r);
        std::cerr<<ss<<std::endl;
      }
      // assert(gens[i][j].r >= gens[i][j-1].r);
      // assert(gens[i][j].pitch >= gens[i][j-1].pitch);
    }
  }

  /*
  1 x Param     param
  param.thSize*param.tSize GenResult
  */
  GenResult *gensbin = new GenResult[param.thSize*param.tSize];
  for(int i=0, idx=0;i<param.thSize;i++)
  {
    for(int j=0;j<param.tSize;j++)
    {
      gensbin[idx++] = gens[i][j];
    }
  }

  std::ofstream out(filepath, std::ios::out | std::ios::binary);
  out.write((const char *)&param, sizeof(Param));
  out.write((const char *)gensbin, sizeof(GenResult)*param.thSize*param.tSize);
  out.close();
}

// Ballistic Solve
class Ballistic
{
public:
  Ballistic(const std::string &filepath);
  ~Ballistic();
  using InArr = const std::vector<double> &;
  using Vec3d = Eigen::Vector3d;
  Param param;
  // return false,(-1, -1, -1) if no solution
  bool solve
    (
      InArr in_yaw,
      InArr in_pitch,
      InArr in_r,
      InArr in_t,
      double &out_yaw,
      double &out_pitch,
      double &out_flight_time
    );
  // return false,(-1, -1, -1) if no solution
  bool solve
    (
      Vec3d p,
      Vec3d v,
      double &out_yaw,
      double &out_pitch,
      double &out_flight_time
    );
private:

  struct TarPos
  {
    double y; // yaw
    double p; // pitch
    double r; // range
    double t; // time
  };
  int tarSize = 0;
  const int tarMaxSize = 1e5+10;
  double *tarY = nullptr, *tarP = nullptr;
  double *tarR = nullptr, *tarT = nullptr;
  bool solve_impl(double &y, double &p, double &ft);
  GenResult thetaInter(double theta, const int ti) noexcept;

  // return -1 if can't find the target
  // which means the target is not reachable
  int targetLowerBound() noexcept;
  double computeDeltaD(const int ti) noexcept;
  TarPos findPos(double t) noexcept;

  GenResult *memory = nullptr;
  GenResult **gens = nullptr;
};


Ballistic::Ballistic(const std::string &filepath)
{
  if(!fs::exists(filepath) || fs::file_size(filepath) == 0)
  {
    throw std::runtime_error("Target file not exist or empty. "+filepath);
  }
  std::ifstream in(filepath, std::ios::in|std::ios::binary);
  if(!in)
  {
    throw std::runtime_error("Can't open target file. "+filepath);
  }

  in.seekg(0, std::ios::end);
  uint64_t fileLength = in.tellg();
  in.seekg(0, std::ios::beg);
  assert(fileLength == (sizeof(param)+param.thSize*param.tSize*sizeof(GenResult)));
  in.read((char *)&param, sizeof(param));

  memory = new GenResult[param.thSize*param.tSize];
  in.read((char *)memory, param.thSize*param.tSize*sizeof(GenResult));

  in.close();
  std::clog<<"b1 "<<param.b1<<std::endl;
  std::clog<<"b2 "<<param.b2<<std::endl;
  std::clog<<"v0 "<<param.v0<<std::endl;
  std::clog<<"g  "<<param.g<<std::endl;
  gens = new GenResult*[param.thSize];
  for(int i=0;i<param.thSize;i++)
  {
    gens[i] = memory+i*param.tSize;
  }
  tarY = new double[tarMaxSize];
  tarP = new double[tarMaxSize];
  tarR = new double[tarMaxSize];
  tarT = new double[tarMaxSize];
}

Ballistic::~Ballistic()
{
  delete[] memory, gens, tarY, tarP, tarR, tarT;
}

bool Ballistic::solve_impl(double &y, double &p, double &ft)
{
  static int ati, bti;
  static double at, bt, adis, bdis, tarRV, aHitT, bHitT, believe_B_rate, HitT;
  static TarPos atarpos, btarpos, hitpos;
  static GenResult ah, bh;

  ati = targetLowerBound();
  bti = ati-1;
  if(ati==-1 && ati==0) // out of range
  {
    y = p = ft = -1;
    return false;
  }
  at = param.startT + ati*param.dt, bt = param.startT + bti*param.dt;
  atarpos = findPos(at), btarpos = findPos(bt);
  ah = thetaInter(atarpos.p, ati), bh = thetaInter(btarpos.p, bti);
  adis = (atarpos.r-ah.r), bdis = (btarpos.r-bh.r);
  believe_B_rate = fabs(bdis)/(fabs(adis)+fabs(bdis)+1e-7);
  tarRV = (atarpos.r-btarpos.r)/(at-bt);
  if(tarRV>=ah.dr_dt || ah.dr_dt>=bh.dr_dt)
  {
    std::cerr<<"Ballistic::solve_impl: target's drdt is too big, ";
    std::cerr<<"is there something getting wrong?"<<std::endl;
    std::cerr<<"Ballistic::solve_impl: at "<<at<<" bt "<<bt<<std::endl;
    std::cerr<<"Ballistic::solve_impl: atr "<<atarpos.r<<" btr "<<btarpos.r<<std::endl;
    std::cerr<<"Ballistic::solve_impl: target's drdt "<<tarRV<<std::endl;
    std::cerr<<"Ballistic::solve_impl: ah.dr_dt "<<ah.dr_dt<<std::endl;
    std::cerr<<"Ballistic::solve_impl: bh.dr_dt "<<bh.dr_dt<<std::endl;
    HitT = inter(bt, at, believe_B_rate);
  }
  else
  {
    aHitT = at + adis/(ah.dr_dt-tarRV);
    bHitT = bt + bdis/(bh.dr_dt-tarRV);
    HitT = inter(bHitT, aHitT, believe_B_rate);
  }
  hitpos = findPos(HitT);
  p = inter(bh.pitch, ah.pitch, (HitT-bt)/(at-bt));
  y = hitpos.y;
  ft = HitT;

  // outputs
  auto ball = BallCalc(param.b1, param.b2, param.v0, param.g, ft, p);
//  printf("yaw %.5f  pitch %.5f flightTime %.4f\n", degree(y), degree(p), ft);
  Vec3d tar, bap;
  tar.x() = hitpos.r * cos(hitpos.p) * cos(hitpos.y);
  tar.y() = hitpos.r * cos(hitpos.p) * sin(hitpos.y);
  tar.z() = hitpos.r * sin(hitpos.p);
  bap.x() = ball.x * cos(y);
  bap.y() = ball.x * sin(y);
  bap.z() = ball.y;
//  printf("tarpos %.7f %.7f %.7f\n", tar.x(), tar.y(), tar.z());
//  printf("bulpos %.7f %.7f %.7f\n", bap.x(), bap.y(), bap.z());
//  printf("dis %.8lf\n\n", (bap-tar).norm());
  return true;
}
bool Ballistic::solve
  (
    Vec3d p,
    Vec3d v,
    double &out_yaw,
    double &out_pitch,
    double &out_flight_time
  )
{
  double perhapsT = std::max(0.0, p.norm() / param.v0-0.1);
  double interDt = 0.01;
  double endT = param.endT;
  if(perhapsT >= endT)
  {
    out_yaw = out_pitch = out_flight_time = -1;
    return false;
  }
  tarSize = 0;
  for(double nowT=perhapsT; nowT<=endT; nowT+=interDt)
  {
    Vec3d nowp = p+nowT*v;
    double xydis = sqrt(nowp.x()*nowp.x() + nowp.y()*nowp.y());
    tarR[tarSize] = nowp.norm();
    tarY[tarSize] = atan2(nowp.y(), nowp.x());
    tarP[tarSize] = atan2(nowp.z(), xydis);
    tarT[tarSize] = nowT;
    tarSize++;
  }
  return solve_impl(out_yaw, out_pitch, out_flight_time);
}
bool Ballistic::solve
  (
    InArr in_yaw,
    InArr in_pitch,
    InArr in_r,
    InArr in_t,
    double &out_yaw,
    double &out_pitch,
    double &out_flight_time
  )
{
  const size_t insize = in_t.size();
  assert(in_yaw.size() == in_pitch.size());
  assert(in_yaw.size() == in_r.size());
  assert(in_yaw.size() == in_t.size());
  assert(in_t.size() >= 2);
  for(int i=1;i<insize;i++)
  {
    assert(in_t[i] > in_t[i-1]);
  }
  assert(insize < tarMaxSize);
  for(int i=0;i<insize;i++) tarY[i] = in_yaw[i];
  for(int i=0;i<insize;i++) tarP[i] = in_pitch[i];
  for(int i=0;i<insize;i++) tarR[i] = in_r[i];
  for(int i=0;i<insize;i++) tarT[i] = in_t[i];
  tarSize = insize;
  return solve_impl(out_yaw, out_pitch, out_flight_time);
}

int Ballistic::targetLowerBound() noexcept
{
// border cases
int minTidx = (int)ceil((tarT[0]-param.startT)/param.dt);
int maxTidx = (int)floor((tarT[tarSize-1]-param.startT)/param.dt);
if(minTidx<0) minTidx = 0;
if(maxTidx>param.tSize-1) maxTidx = param.tSize-1;
double maxDeltaD = computeDeltaD(minTidx);
double minDeltaD = computeDeltaD(maxTidx);
if(fabs(maxDeltaD) <= 1e-3) return maxTidx;
if(fabs(minDeltaD) <= 1e-3) return minTidx;
if(minDeltaD*maxDeltaD >= 0) return -1;// can't find a solution

// start bisection
int l = minTidx, r = maxTidx;
int ans = l;
while(l<=r)
{
int mid = (l+r)>>1;
double deltaD = computeDeltaD(mid);
if(fabs(deltaD) <= 1e-3)
{
ans = mid;
break;
}
else if(deltaD < 0)
{
ans = mid;
r = mid-1;
}
else if(deltaD > 0)
{
l = mid+1;
}
}
return ans;
}
double Ballistic::computeDeltaD(const int ti) noexcept
{
double t = param.startT + ti*param.dt;
TarPos tarp = findPos(t);
auto inter = thetaInter(tarp.p, ti);
return tarp.r-inter.r;
}

GenResult Ballistic::thetaInter(double theta, const int ti) noexcept
{
if(!(param.startTheta <= theta && theta <= param.endTheta))
{
std::cerr<<"Ballistic::thetaInter: theta out of range."<<std::endl;
std::cerr<<"startTh: "<<degree(param.startPitch)<<std::endl;
std::cerr<<"endTh:   "<<degree(param.endTheta)<<std::endl;
std::cerr<<"interTh: "<<degree(theta)<<std::endl;
if(theta < param.startTheta) theta = param.startTheta;
if(theta < param.endTheta) theta = param.endTheta;
}

if(theta==param.startTheta)
return gens[0][ti];
if(theta==param.endTheta)
return gens[param.thSize-1][ti];
int i = (int)floor((theta-param.startTheta)/param.dtheta);
double preth = param.startTheta + i*param.dtheta;
double nexth = param.startTheta + (i+1)*param.dtheta;
double rate = (theta-preth)/(nexth-preth);
GenResult &pre=gens[i][ti], &nex=gens[i+1][ti];
GenResult res;
res.r=inter(pre.r, nex.r, rate),
  res.pitch=inter(pre.pitch, nex.pitch, rate),
  res.t=param.startT+ti*param.dt,
  res.theta=theta,
  res.dr_dt=inter(pre.dr_dt, nex.dr_dt, rate);
return res;
}

Ballistic::TarPos Ballistic::findPos(double t) noexcept
{
if(!(tarT[0]<=t && t<=tarT[tarSize-1]))
{
std::cerr<<"Ballistic::findPos: find T out of range."<<std::endl;
std::cerr<<"Ballistic::findPos: target time start: "<<tarT[0]<<std::endl;
std::cerr<<"Ballistic::findPos: target time end: "<<tarT[tarSize-1]<<std::endl;
std::cerr<<"Ballistic::findPos: find T: "<<t<<std::endl;
if(t<tarT[0]) t = tarT[0];
if(t>tarT[tarSize-1]) t = tarT[tarSize-1];
}

size_t idx = std::lower_bound(tarT, tarT+tarSize, t)-tarT;
double rate;
TarPos res;
if(idx == 0)
{
res.p=tarP[0], res.y=tarY[0],
  res.t=t,       res.r=tarR[0];
}
else
{
rate = (t-tarT[idx-1]) / (tarT[idx]-tarT[idx-1]);
res.t = t;
res.r = inter(tarR[idx-1], tarR[idx], rate);
res.p = inter(tarP[idx-1], tarP[idx], rate);
res.y = inter(tarY[idx-1], tarY[idx], rate);
}
return res;
}


}

#endif //SENTRY_AUTOSYSTEM_BULLETSOLVE_HPP
