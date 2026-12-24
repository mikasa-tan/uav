#include <onboard_detector/depth_clusters.h>
#include <cassert>
#include <iostream>
#include <fstream>
#include <chrono>
#include <limits>
using namespace onboardDetector;
std::vector<float> render(double boxX,double boxY,bool object,int w=160,int h=120,double focal=0,double wall=4.){
  std::vector<float> d(w*h);double fx=focal>0?focal:w/1.6,fy=fx;
  for(int v=0;v<h;++v)for(int u=0;u<w;++u){
    Vec ray={{1.,-(u-w/2.)/fx,-(v-h/2.)/fy}};double z=wall;
    if(ray[2]<0)z=std::min(z,-1.2/ray[2]);
    if(object){Vec lo={{boxX-.3,boxY-.3,-1.2}},hi={{boxX+.3,boxY+.3,.4}};
      double near=0,far=100;
      for(int a=0;a<3;++a){if(std::abs(ray[a])<1e-12){if(lo[a]>0||hi[a]<0)far=-1;}
        else {double x=lo[a]/ray[a],y=hi[a]/ray[a];near=std::max(near,std::min(x,y));far=std::min(far,std::max(x,y));}}
      if(near>0&&near<=far)z=std::min(z,near);
    }d[v*w+u]=float(z);
  }return d;
}
int main(int argc,char** argv){
  std::array<double,9> r={{0,0,1,-1,0,0,0,-1,0}};std::array<double,4> k={{100,100,80,60}};
  auto wall=detectDepth(render(2,0,false),160,120,k,r,{{0,0,1.2}});
  assert(wall.objects.empty());
  // A far wall clears local rays without becoming a local occupied endpoint.
  std::vector<float> far(160*120,8.836f);
  auto farScene=detectDepth(far,160,120,k,r,{{0,0,1.2}},10.);
  assert(farScene.objects.empty()&&farScene.labels[61*160+81]==-3);
  for(float invalid:{0.f,65.535f,10.f,std::numeric_limits<float>::infinity()}){
    far[61*160+81]=invalid;
    auto checked=detectDepth(far,160,120,k,r,{{0,0,1.2}},10.);
    assert(checked.labels[61*160+81]==-2);
  }
  for(double x:{2.,3.9}){
    auto depths=render(x,0,true);auto scene=detectDepth(depths,160,120,k,r,{{0,0,1.2}});
    assert(!scene.objects.empty());size_t objectPixels=0;
    for(int v=1;v<119;v+=2)for(int u=1;u<159;u+=2){int i=v*160+u;
      if(scene.labels[i]>0){assert(depths[i]<4.);++objectPixels;}
      if(depths[i]==4.)assert(scene.labels[i]<=0);
    }
    assert(objectPixels>24);
  }
  // A sub-threshold isolated point must remain unresolved, never static.
  auto depths=render(2,0,false);depths[61*160+81]=1.;
  auto scene=detectDepth(depths,160,120,k,r,{{0,0,1.2}});
  assert(scene.labels[61*160+81]==-1);
  try {detectDepth({},160,120,k,r,{{0,0,1.2}});assert(false);}catch(const std::invalid_argument&){}
  if(argc>=2){
    const bool wide=argc==3;
    std::ofstream out(argv[1]);assert(out.good());
    out<<"stamp,x,y,z,sx,sy,sz,count,processing_ms,dt\n";
    const std::array<double,4> fullK={{319.9348449707031,319.9348449707031,320,240}};
    for(int i=0;i<(wide?201:81);++i){
      const double y=wide?-3.+.03*i:-.8+.02*i;auto input=render(2,y,true,640,480,fullK[0],wide?9.:4.);
      auto began=std::chrono::steady_clock::now();auto result=detectDepth(input,640,480,fullK,r,{{0,0,1.2}},wide?10.:5.);
      double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
      if(wide&&result.objects.empty()){out<<10+i*.06<<",0,0,0,0,0,0,0,"<<ms<<",0.06\n";continue;}
      if(result.objects.size()!=1){
        std::cerr<<"frame="<<i<<" objects="<<result.objects.size()<<"\n";
        for(const auto& b:result.objects)std::cerr<<"center="<<b.center[0]<<","<<b.center[1]<<","<<b.center[2]
          <<" size="<<b.size[0]<<","<<b.size[1]<<","<<b.size[2]<<" pixels="<<b.pixels.size()<<"\n";
        return 2;
      }
      const auto& box=result.objects[0];
      out<<10+i*.04;for(auto v:box.center)out<<","<<v;for(auto v:box.size)out<<","<<v;
      out<<","<<box.pixels.size()<<","<<ms<<","<<(wide?.06:.04)<<"\n";
    }
  }
  std::cout<<"depth clustering: wall, crossing box, near-wall box, pixel provenance, unresolved returns passed\n";
}
