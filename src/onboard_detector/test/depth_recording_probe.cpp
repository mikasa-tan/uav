// Offline bridge for recorded depth tests; input: K[4], R[9], t[3], float depth[640*480].
#include <onboard_detector/depth_clusters.h>
#include <fstream>
#include <iostream>
int main(int argc,char**argv){
  if(argc!=3)return 2;
  std::ifstream in(argv[1],std::ios::binary);std::array<double,4> k;std::array<double,9> r;
  onboardDetector::Vec t;std::vector<float> d(640*480);
  in.read(reinterpret_cast<char*>(k.data()),sizeof(k));in.read(reinterpret_cast<char*>(r.data()),sizeof(r));
  in.read(reinterpret_cast<char*>(t.data()),sizeof(t));in.read(reinterpret_cast<char*>(d.data()),d.size()*sizeof(float));
  if(!in)return 3;
  auto result=onboardDetector::detectDepth(d,640,480,k,r,t,10.);
  std::ofstream out(argv[2],std::ios::binary);out.write(reinterpret_cast<char*>(result.labels.data()),result.labels.size()*sizeof(int32_t));
  std::cout<<"[";
  for(size_t i=0;i<result.objects.size();++i){if(i)std::cout<<",";auto& o=result.objects[i];
    std::cout<<"{\"position\":["<<o.center[0]<<","<<o.center[1]<<","<<o.center[2]<<"],\"size\":["
             <<o.size[0]<<","<<o.size[1]<<","<<o.size[2]<<"]}";}
  std::cout<<"]\n";return out?0:4;
}
