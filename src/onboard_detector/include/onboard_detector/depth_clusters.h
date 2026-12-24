#pragma once
// U-depth + density clustering derived from the Intent-MPC perception design.
// Original pixel indices survive voxel reduction; no box-wide label transfer.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <numeric>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace onboardDetector {
using Vec = std::array<double,3>;
inline Vec sub(Vec a,Vec b){return {{a[0]-b[0],a[1]-b[1],a[2]-b[2]}};}
inline double dot(Vec a,Vec b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline Vec cross(Vec a,Vec b){return {{a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}};}
struct PixelPoint {Vec p; int pixel; double depth; int column;};
struct Cluster {Vec center,size; std::vector<int> pixels; double support;};
struct DepthResult {std::vector<int32_t> labels; std::vector<Cluster> objects;};
struct Key {
  int x,y,z;
  bool operator==(const Key& b) const{return x==b.x&&y==b.y&&z==b.z;}
};
struct Hash {size_t operator()(const Key& k) const {
  return (uint64_t(uint32_t(k.x))*73856093u)^(uint64_t(uint32_t(k.y))*19349663u)^(uint64_t(uint32_t(k.z))*83492791u);
}};
inline Key cell(Vec p,double r){return {int(std::floor(p[0]/r)),int(std::floor(p[1]/r)),int(std::floor(p[2]/r))};}

// Intent-MPC's DBSCAN neighbourhood expansion, indexed spatially instead of
// scanning every point for each query. The radius here is metres, not squared.
inline std::vector<std::vector<int>> densityClusters(const std::vector<PixelPoint>& points){
  const double voxel=.04, eps=.12;
  std::unordered_map<Key,int,Hash> cells;
  std::vector<Vec> centers; std::vector<std::vector<int>> members;
  for(size_t i=0;i<points.size();++i){
    auto k=cell(points[i].p,voxel); auto it=cells.find(k);
    if(it==cells.end()){int id=int(centers.size()); cells[k]=id; centers.push_back(points[i].p); members.push_back({int(i)});}
    else members[it->second].push_back(int(i));
  }
  std::unordered_map<Key,std::vector<int>,Hash> buckets;
  for(size_t i=0;i<centers.size();++i) buckets[cell(centers[i],eps)].push_back(int(i));
  auto neighbours=[&](int i){
    std::vector<int> out; auto k=cell(centers[i],eps);
    for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z){
      auto it=buckets.find({k.x+x,k.y+y,k.z+z}); if(it==buckets.end())continue;
      for(auto j:it->second){auto d=sub(centers[i],centers[j]);if(dot(d,d)<=eps*eps)out.push_back(j);}
    }return out;
  };
  std::vector<int> label(centers.size(),-1); std::vector<std::vector<int>> groups;
  for(size_t seed=0;seed<centers.size();++seed){
    if(label[seed]!=-1)continue;
    auto queue=neighbours(int(seed));
    if(queue.size()<3){label[seed]=-2;continue;}
    int id=int(groups.size()); groups.push_back({}); label[seed]=id;
    for(size_t q=0;q<queue.size();++q){
      int i=queue[q]; if(label[i]>=0)continue;
      bool expand=label[i]==-1; label[i]=id;
      if(expand){auto n=neighbours(i);if(n.size()>=3)queue.insert(queue.end(),n.begin(),n.end());}
    }
  }
  for(size_t i=0;i<label.size();++i)if(label[i]>=0)
    groups[label[i]].insert(groups[label[i]].end(),members[i].begin(),members[i].end());
  return groups;
}

// Only recover ambiguous sampled endpoints with two consistent same-surface neighbours.
// Structural background (0), invalid (-2), far rays (-3), and conflicting owners are untouched.
inline void recoverBoundary(DepthResult& result,const std::vector<PixelPoint>& points,int width,int height) {
  const auto labels=result.labels;
  std::vector<int> index(labels.size(),-1);
  for(size_t i=0;i<points.size();++i)index[points[i].pixel]=int(i);
  for(const auto& point:points) {
    if(labels[point.pixel]!=-1)continue;
    const int u=point.pixel%width,v=point.pixel/width;
    int owner=0,support=0;bool conflict=false;
    for(const auto& d:std::array<std::array<int,2>,4>{{{{-2,0}},{{2,0}},{{0,-2}},{{0,2}}}}) {
      int x=u+d[0],y=v+d[1];if(x<0||x>=width||y<0||y>=height)continue;
      int pixel=y*width+x,id=labels[pixel];if(id<=0||index[pixel]<0)continue;
      const auto& other=points[index[pixel]];auto delta=sub(point.p,other.p);
      if(std::abs(point.depth-other.depth)>.04||dot(delta,delta)>.06*.06)continue;
      if(owner && owner!=id)conflict=true;
      owner=id;++support;
    }
    if(conflict||support<2||owner<=0||size_t(owner)>result.objects.size())continue;
    auto& object=result.objects[owner-1];object.pixels.push_back(point.pixel);result.labels[point.pixel]=owner;
    for(int a=0;a<3;++a) {
      double lo=std::min(object.center[a]-object.size[a]/2,point.p[a]-.05);
      double hi=std::max(object.center[a]+object.size[a]/2,point.p[a]+.05);
      object.center[a]=(lo+hi)/2;object.size[a]=hi-lo;
    }
  }
}

inline DepthResult detectDepth(const std::vector<float>& depth,int width,int height,
    const std::array<double,4>& k,const std::array<double,9>& rotation,Vec origin,double sensorMax=5.,
    double maxObjectHeight=2.5){
  if(!std::isfinite(sensorMax)||sensorMax<5.||sensorMax>60.)throw std::invalid_argument("invalid_sensor_range");
  if(width<10||height<10||width>1280||height>720||depth.size()!=size_t(width*height)||!(k[0]>0&&k[1]>0))
    throw std::invalid_argument("invalid_depth_geometry");
  for(auto v:k)if(!std::isfinite(v))throw std::invalid_argument("invalid_intrinsics");
  for(auto v:rotation)if(!std::isfinite(v))throw std::invalid_argument("invalid_rotation");
  for(auto v:origin)if(!std::isfinite(v))throw std::invalid_argument("invalid_origin");
  DepthResult result; result.labels.assign(depth.size(),-2);
  std::vector<PixelPoint> points;
  const int bins=64;
  std::vector<int> histogram(width*bins,0);
  for(int v=1;v<height-1;v+=2)for(int u=1;u<width-1;u+=2){
    int pixel=v*width+u; double z=depth[pixel]; if(!std::isfinite(z)||z<.2||z>=sensorMax)continue;
    if(z>5.){result.labels[pixel]=-3;continue;}
    Vec camera={{(u-k[2])*z/k[0],(v-k[3])*z/k[1],z}},p=origin;
    for(int a=0;a<3;++a)for(int b=0;b<3;++b)p[a]+=rotation[3*a+b]*camera[b];
    result.labels[pixel]=-1;
    points.push_back({p,pixel,z,u});
    if(p[2]>.15)++histogram[u*bins+int(z/.08)];
  }
  if(points.size()<32&&std::count(result.labels.begin(),result.labels.end(),-3)<32)throw std::invalid_argument("insufficient_depth");
  // Remove only horizontal floor endpoints, never the entire bottom of a box.
  std::vector<PixelPoint> foreground;
  for(const auto& point:points){
    int pixel=point.pixel,u=pixel%width,v=pixel/width;
    bool floor=false;
    if(point.p[2]<.15){
      auto project=[&](int x,int y){double z=depth[y*width+x];Vec c={{(x-k[2])*z/k[0],(y-k[3])*z/k[1],z}},p=origin;
        for(int a=0;a<3;++a)for(int b=0;b<3;++b)p[a]+=rotation[3*a+b]*c[b];
        return p;};
      // At a silhouette one forward neighbour can belong to the object. Use
      // either side, while requiring both neighbours to lie on the same level.
      for(int du:{-2,2})for(int dv:{-2,2}){
        if(u+du<0||u+du>=width||v+dv<0||v+dv>=height)continue;
        auto a=project(u+du,v),b=project(u,v+dv);
        if(std::abs(a[2]-point.p[2])>.015||std::abs(b[2]-point.p[2])>.015)continue;
        auto normal=cross(sub(a,point.p),sub(b,point.p));
        floor=floor||(std::isfinite(dot(normal,normal))&&dot(normal,normal)>1e-14&&std::abs(normal[2])>.9*std::sqrt(dot(normal,normal)));
      }
    }
    if(floor)result.labels[pixel]=0;else foreground.push_back(point);
  }
  auto groups=densityClusters(foreground);
  for(size_t g=0;g<groups.size();++g){
    auto indices=groups[g];if(indices.size()<24)continue;
    Vec lo=foreground[indices[0]].p,hi=lo;
    for(auto i:indices)for(int a=0;a<3;++a){lo[a]=std::min(lo[a],foreground[i].p[a]);hi[a]=std::max(hi[a],foreground[i].p[a]);}
    if(std::max(hi[0]-lo[0],hi[1]-lo[1])>2.||hi[2]-lo[2]>maxObjectHeight){
      // Fit the dominant structural plane, then re-cluster its actual outliers.
      // A nearby object's pixels must not inherit the wall's background label.
      Vec best={{0,0,0}},base={{0,0,0}};size_t bestCount=0;
      // Axis-plane hypotheses are fitted from the points, not a world map.
      for(int axis=0;axis<3;++axis){
        std::unordered_map<int,int> bins;int bin=0,count=0;
        for(auto i:indices){int key=int(std::floor(foreground[i].p[axis]/.02));if(++bins[key]>count){count=bins[key];bin=key;}}
        Vec a={{0,0,0}},normal={{0,0,0}};a[axis]=(bin+.5)*.02;normal[axis]=1.;size_t support=0;
        for(auto i:indices)support+=std::abs(foreground[i].p[axis]-a[axis])<.025;
        if(support>bestCount){bestCount=support;best=normal;base=a;}
      }
      uint32_t rng=uint32_t(indices.size()+937);
      auto next=[&](){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;return rng%indices.size();};
      for(size_t trial=0;trial<48;++trial){
        Vec a=foreground[indices[next()]].p;
        Vec b=foreground[indices[next()]].p,c=foreground[indices[next()]].p;
        Vec normal=cross(sub(b,a),sub(c,a));double length=std::sqrt(dot(normal,normal));if(length<.05)continue;
        for(auto& x:normal)x/=length;
        size_t count=0;
        for(auto i:indices)count+=std::abs(dot(normal,sub(foreground[i].p,a)))<.025;
        if(count>bestCount){bestCount=count;best=normal;base=a;}
      }
      if(bestCount>indices.size()*.65){
        Vec planeLo={{1e9,1e9,1e9}},planeHi={{-1e9,-1e9,-1e9}};
        std::vector<int> inliers;
        for(auto i:indices)if(std::abs(dot(best,sub(foreground[i].p,base)))<.025){
          inliers.push_back(i);
          for(int a=0;a<3;++a){planeLo[a]=std::min(planeLo[a],foreground[i].p[a]);planeHi[a]=std::max(planeHi[a],foreground[i].p[a]);}
        }
        const bool structural=std::max(planeHi[0]-planeLo[0],planeHi[1]-planeLo[1])>2.||planeHi[2]-planeLo[2]>maxObjectHeight;
        std::vector<PixelPoint> residual;std::vector<int> back;
        for(auto i:indices){
          if(std::abs(dot(best,sub(foreground[i].p,base)))<.025){
            if(structural)result.labels[foreground[i].pixel]=0;
          }
          else{residual.push_back(foreground[i]);back.push_back(i);}
        }
        // A compact box face attached to a long floor-edge fragment is an
        // object candidate, even though the original merged cluster was large.
        if(!structural&&inliers.size()<indices.size())groups.push_back(std::move(inliers));
        for(auto group:densityClusters(residual)){for(auto& i:group)i=back[i];if(group.size()<indices.size())groups.push_back(std::move(group));}
      }
      continue;
    }
    double supported=0;for(auto i:indices){const auto& p=foreground[i];supported+=histogram[p.column*bins+int(p.depth/.08)]>=3;}
    if(supported/indices.size()<.5)continue; // Sparse returns stay pending, not background.
    std::array<double,3> extent={{hi[0]-lo[0],hi[1]-lo[1],hi[2]-lo[2]}};
    auto sorted=extent;std::sort(sorted.begin(),sorted.end());if(sorted[1]<.10)continue;
    if(result.objects.size()>=32)throw std::invalid_argument("depth_cluster_limit");
    Cluster box;box.support=supported/indices.size();Vec away;
    for(int a=0;a<3;++a){box.center[a]=(lo[a]+hi[a])/2;away[a]=box.center[a]-origin[a];}
    double length=std::sqrt(dot(away,away));
    for(int a=0;a<3;++a){away[a]/=std::max(length,1e-6);box.center[a]+=.2*away[a];box.size[a]=std::max(.2,extent[a]+.4*std::abs(away[a]))+.1;}
    int id=int(result.objects.size())+1;
    for(auto i:indices){box.pixels.push_back(foreground[i].pixel);result.labels[foreground[i].pixel]=id;}
    result.objects.push_back(std::move(box));
  }
  // Plane extraction can split two visible faces of the same object. Rejoin
  // actual touching surfaces, not overlapping padded boxes (which may contain walls).
  std::vector<int> pointIndex(depth.size(),-1);
  for(size_t i=0;i<points.size();++i)pointIndex[points[i].pixel]=int(i);
  auto bounds=[&](const std::vector<int>& pixels){
    Vec lo={{1e9,1e9,1e9}},hi={{-1e9,-1e9,-1e9}};
    for(int pixel:pixels)for(int a=0;a<3;++a){double v=points[pointIndex[pixel]].p[a];lo[a]=std::min(lo[a],v);hi[a]=std::max(hi[a],v);}
    return std::make_pair(lo,hi);
  };
  bool merged=true;
  while(merged){merged=false;
  for(size_t i=0;i<result.objects.size();++i)for(size_t j=i+1;j<result.objects.size();){
    std::unordered_map<Key,std::vector<Vec>,Hash> surface;
    for(int pixel:result.objects[i].pixels){auto p=points[pointIndex[pixel]].p;surface[cell(p,.12)].push_back(p);}
    int contacts=0;
    for(int pixel:result.objects[j].pixels){
      auto p=points[pointIndex[pixel]].p;auto k0=cell(p,.12);bool contact=false;
      for(int x=-1;x<=1&&!contact;++x)for(int y=-1;y<=1&&!contact;++y)for(int z=-1;z<=1&&!contact;++z){
        auto it=surface.find({k0.x+x,k0.y+y,k0.z+z});if(it==surface.end())continue;
        for(auto q:it->second){auto d=sub(p,q);if(dot(d,d)<.0144){contact=true;break;}}
      }
      if(contact&&++contacts>=3)break;
    }
    auto combined=result.objects[i].pixels;
    combined.insert(combined.end(),result.objects[j].pixels.begin(),result.objects[j].pixels.end());
    auto range=bounds(combined);auto extent=sub(range.second,range.first);
    if(contacts>=3&&std::max(extent[0],extent[1])<=2.&&extent[2]<=maxObjectHeight){
      result.objects[i].pixels=std::move(combined);result.objects.erase(result.objects.begin()+j);merged=true;
    }else ++j;
  }}
  for(size_t i=0;i<result.objects.size();++i){
    auto& box=result.objects[i];auto range=bounds(box.pixels);Vec extent=sub(range.second,range.first),away;
    for(int a=0;a<3;++a){box.center[a]=(range.first[a]+range.second[a])/2;away[a]=box.center[a]-origin[a];}
    double length=std::sqrt(dot(away,away));
    for(int a=0;a<3;++a){
      double hidden=extent[a]<.2?.4*std::abs(away[a])/std::max(length,1e-6):0.;
      box.center[a]+=std::copysign(hidden/2,away[a]);box.size[a]=std::max(.2,extent[a]+hidden)+.1;
    }
    for(int pixel:box.pixels)result.labels[pixel]=int(i)+1;
  }
  recoverBoundary(result,points,width,height);
  return result;
}
}
