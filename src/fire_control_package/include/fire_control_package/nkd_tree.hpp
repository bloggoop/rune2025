#include <vector>
#include <cstdio>
#include <iostream>
#include <stack>
#include <functional>
#include <algorithm>
#include <cmath>
#include <deque>
#include <Eigen/Core>
#include <queue>

namespace NKDTREE
{
using Scalar = double;
using Vec2 = Eigen::Vector2d;
struct KDPoint
{
  Scalar v[2];
  Scalar &x=v[0], &y=v[1];
  double pitch;
  double t;
  double dx_dpitch, dy_dpitch;
  double dx_dt, dy_dt;
  double dx_db1, dy_db1;
  double dx_db2, dy_db2; 
  KDPoint(const Scalar& X=0, const Scalar& Y=0)
  {
    v[0] = X;
    v[1] = Y;
  }
  KDPoint(const KDPoint& rhs)
  {
    v[0] = rhs.x;
    v[1] = rhs.y;
    pitch = rhs.pitch;
    t = rhs.t;
    dx_dpitch =rhs.dx_dpitch;
    dy_dpitch =rhs.dy_dpitch;
    dx_dt =rhs.dx_dt;
    dy_dt =rhs.dy_dt;
    dx_db1 =rhs.dx_db1;
    dy_db1 =rhs.dy_db1;
    dx_db2 =rhs.dx_db2; 
    dy_db2 =rhs.dy_db2; 
  }
  void operator = (const KDPoint& rhs)
  {
    v[0] = rhs.x;
    v[1] = rhs.y;
    pitch = rhs.pitch;
    t = rhs.t;
    dx_dpitch =rhs.dx_dpitch;
    dy_dpitch =rhs.dy_dpitch;
    dx_dt =rhs.dx_dt;
    dy_dt =rhs.dy_dt;
    dx_db1 =rhs.dx_db1;
    dy_db1 =rhs.dy_db1;
    dx_db2 =rhs.dx_db2; 
    dy_db2 =rhs.dy_db2; 
  }
};


class KDTree
{
public:
  KDTree(
    const Scalar &dpitch_, const Scalar & dt_,
    const Scalar &startPitch_, const Scalar & endPitch_,
    const Scalar &startT_, const Scalar & endT_
    );
  // const float ALPHA = 0.65; // only build, not used
  
  // 1.145e14
  const Scalar INF = 1.145e14;
  KDPoint query(
    const std::vector<Vec2>& tarpos, 
    const std::vector<Scalar> &t,
    const double timePerhaps = -1
    );
  void init(
    const std::vector<std::vector<KDPoint>> &points, 
    const std::vector<Scalar> &t);

  const Scalar dpitch, dt;
  const Scalar startPitch, endPitch;
  const Scalar startT, endT;
  const size_t pitchSize, tSize;
private:
  struct KDTreeNode
  {
    KDPoint point;
    uint8_t w;
    int size;
    // KDTreeNode *fa;
    KDTreeNode *ls,*rs;
    Scalar maxx[2];
    Scalar minn[2];
  };

  std::vector<KDTreeNode*> trees;
  std::vector<Scalar> treeTimes;

  std::vector<KDPoint> array;
  std::function<bool(const KDPoint &, const KDPoint &)> cmp[2];

  std::vector<KDTreeNode*> memoryRecord;
  std::queue<KDTreeNode*> buff;
  void allocM(const int size);
  KDTreeNode* newNode();
  
  uint8_t getDimension(std::vector<KDPoint>& point, const int l, const int r);
  void build(std::vector<KDPoint>& points, KDTreeNode* &p, const int l, const int r);
  void update(KDTreeNode* p);
  void query(KDTreeNode* p, const KDPoint& point, Scalar& dis, KDPoint& neighbor);

  Scalar getDisSQ(const KDPoint& a, const KDPoint& b);
  Scalar getMaxDisSQ(KDTreeNode* p, const KDPoint& a);
  Scalar getMinDisSQ(KDTreeNode* p, const KDPoint& a);


};


}
