#include "fire_control_package/nkd_tree.hpp"
using namespace NKDTREE;


KDTree::KDTree(
  const Scalar &dpitch_, const Scalar & dt_,
  const Scalar &startPitch_, const Scalar & endPitch_,
  const Scalar &startT_, const Scalar & endT_):
  dpitch(dpitch_), dt(dt_),
  startPitch(startPitch_), endPitch(endPitch_),
  startT(startT_), endT(endT_),
  pitchSize(round((endPitch_-startPitch_)/dpitch)+1),
  tSize(round((endT_-startT_)/dt)+1)
{
  for(int i=0;i<2;i++)
  {
    cmp[i] = 
      [i](const KDPoint &a, const KDPoint &b)->bool
      {
        return a.v[i] < b.v[i];
      };
  }
  allocM(tSize*pitchSize);
}
KDPoint KDTree::query(
  const std::vector<Vec2>& tarpos, 
  const std::vector<Scalar> &t,
  const double timePerhaps)
{
  assert(t.size() == tarpos.size());
  assert(t.size() >= 2);
  const size_t tLen = t.size();
  for(size_t i=0;i+1<tLen;++i)
  {
    assert(t[i]<t[i+1]);
  }

  Scalar tMin=t[0], tMax=*t.rbegin();
  if(startT<timePerhaps && timePerhaps<endT)
  {
    tMin=timePerhaps-0.1, 
    tMax=timePerhaps+0.1;
  }
  if(tMin<startT+1e-5) tMin = startT+1e-5;
  if(tMax>endT-1e-5) tMax = endT-1e-5;
  size_t l=(size_t)floor((tMin-startT)/dt);
  size_t r=(size_t)ceil((tMax-startT)/dt);

  size_t j = 0;
  Vec2 nowPos;
  Scalar nowt = startT+l*dt;
  KDPoint temp;
  Scalar resDis=INF;
  KDPoint resNeighbor(-1, -1);
  for(size_t i=l;i<=r;++i)
  {
    nowt+=dt;
    while(nowt>t[j+1]) ++j;
    if(t[j+1]-t[j] < 1e-5)
      continue;
    nowPos = tarpos[j] + (tarpos[j+1]-tarpos[j])*(nowt-t[j])/(t[j+1]-t[j]);
    temp.x=nowPos.x(), temp.y=nowPos.y();
    
    query(trees[i], temp, resDis, resNeighbor);
  }
  return resNeighbor;
}
void KDTree::init(
  const std::vector<std::vector<KDPoint>> &points, 
  const std::vector<Scalar> &t)
{
  assert(points.size() == t.size());
  assert(t.size() == tSize);
  treeTimes = t;
  trees.resize(t.size(), nullptr);
  for(size_t i=0; i<tSize; ++i)
  {
    assert(points[i].size() == pitchSize);
    array = points[i];
    build(array, trees[i], 0, pitchSize-1);
    // std::cout<<i<<" "<<trees[i]<<" "<<trees[i]->size<<std::endl;
  }
}
void KDTree::allocM(const int size)
{
  auto newm = new KDTreeNode[size];
  for(int i=0;i<size;i++)
    buff.push(newm+i);
  memoryRecord.push_back(newm);
}
KDTree::KDTreeNode* KDTree::newNode()
{
  KDTreeNode* temp = nullptr;
  if(buff.empty())
  {
    allocM(100);
  }
  temp = buff.front();
  buff.pop();
  temp->ls = temp->rs = nullptr;
  return temp;
}
uint8_t KDTree::getDimension(
  std::vector<KDPoint>& point, 
  const int l, const int r)
{
  Scalar mean[2] = {0}, std[2] = {0};
  for(int j=l;j<=r;++j)
  {
    mean[0] += point[j].x;
    mean[1] += point[j].y;
  }
  mean[0] /= (r-l+1);
  mean[1] /= (r-l+1);
  for(int j=l;j<=r;++j)
  {
    std[0] += (point[j].x-mean[0])*(point[j].x-mean[0]);
    std[1] += (point[j].y-mean[1])*(point[j].y-mean[1]);
  }
  return std[0] < std[1] ? 1 : 0;
}
void KDTree::build(
  std::vector<KDPoint>& points, 
  KDTreeNode* &p, 
  const int l, const int r)
{
  if(l>r)
  {
    p = nullptr;
    return ;
  }
  int mid = (l+r)>>1;
  uint8_t w = getDimension(points, l, r);
  p = newNode();
  p->w = w;
  std::nth_element(points.begin()+l, points.begin()+mid, points.begin()+r+1, cmp[w]);
  p->point = points[mid];
  build(points, p->ls, l, mid-1);
  build(points, p->rs, mid+1, r);
  update(p);
}

void KDTree::update(KDTreeNode* p)
{
  p->maxx[0] = p->minn[0] = p->point.v[0];
  p->maxx[1] = p->minn[1] = p->point.v[1];
  p->size = 1;
  if(p->ls != nullptr)
  {
    p->size += p->ls->size;
    if(p->ls->maxx[0] > p->maxx[0])
      p->maxx[0] = p->ls->maxx[0];
    if(p->ls->maxx[1] > p->maxx[1])
      p->maxx[1] = p->ls->maxx[1];
    if(p->ls->minn[0] < p->minn[0])
      p->minn[0] = p->ls->minn[0];
    if(p->ls->minn[1] < p->minn[1])
      p->minn[1] = p->ls->minn[1];
  }
  if(p->rs != nullptr)
  {
    p->size += p->rs->size;
    if(p->rs->maxx[0] > p->maxx[0])
      p->maxx[0] = p->rs->maxx[0];
    if(p->rs->maxx[1] > p->maxx[1])
      p->maxx[1] = p->rs->maxx[1];
    if(p->rs->minn[0] < p->minn[0])
      p->minn[0] = p->rs->minn[0];
    if(p->rs->minn[1] < p->minn[1])
      p->minn[1] = p->rs->minn[1];
  }
}

void KDTree::query(
  KDTree::KDTreeNode* p, 
  const KDPoint& point, 
  Scalar& dis, 
  KDPoint& neighbor)
{
  if(p == nullptr) return ;
  // printf("Q %x size %d ls %x rs %x nowdis %f ppos(%f, %f)\n", p, p->size, p->ls, p->rs, dis, p->point.x, p->point.y);
  Scalar nowDis = getDisSQ(point, p->point);
  if(nowDis < dis)
  {
    dis = nowDis,
    neighbor = p->point;
  }
  Scalar dL = INF, dR = INF;
  if(p->ls != nullptr) dL = getMinDisSQ(p->ls, point);
  if(p->rs != nullptr) dR = getMinDisSQ(p->rs, point);
  if(dL < dR)
  {
    if(dL < dis) query(p->ls, point, dis, neighbor);
    if(dR < dis) query(p->rs, point, dis, neighbor);
  }
  else 
  {
    if(dR < dis) query(p->rs, point, dis, neighbor);
    if(dL < dis) query(p->ls, point, dis, neighbor);
  }
}

Scalar KDTree::getDisSQ(const KDPoint& a, const KDPoint& b)
{
  // return sqrt((a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y));
  return (a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y);
}
Scalar KDTree::getMaxDisSQ(KDTreeNode* p, const KDPoint& a)
{
  static KDPoint b;
  b.v[0] = (p->maxx[0]+p->minn[0] < a.v[0]*2) ? p->minn[0] : p->maxx[0];
  b.v[1] = (p->maxx[1]+p->minn[1] < a.v[1]*2) ? p->minn[1] : p->maxx[1];
  return getDisSQ(a, b);
}
Scalar KDTree::getMinDisSQ(KDTreeNode* p, const KDPoint& a)
{
  static KDPoint b;
  b.v[0] = std::min(std::max(a.v[0], p->minn[0]), p->maxx[0]);
  b.v[1] = std::min(std::max(a.v[1], p->minn[1]), p->maxx[1]);
  return getDisSQ(a, b);
}
