// Recorded-frame regression using the production RayCaster and depth endpoint protection.
#include <plan_env/raycast.h>
#include <array>
#include <cstdint>
#include <vector>
#include <unordered_set>
#include <fstream>
#include <iostream>
#include <cmath>
#include <limits>
#include <algorithm>
using V=std::array<double,3>;using I=std::array<int,3>;
const V origin={-12.,-10.,-.2},upper={12.,10.,3.8};
V camera;std::array<double,9> rotation;
double norm(V p){return std::sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]);}
V diff(V a,V b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
I index(V p){I r;for(int a=0;a<3;++a)r[a]=int(std::floor((p[a]-origin[a])*10.));return r;}
bool inside(I i){return i[0]>=0&&i[0]<240&&i[1]>=0&&i[1]<200&&i[2]>=0&&i[2]<40;}
bool inside(V p){for(int a=0;a<3;++a)if(p[a]<origin[a]+1e-4||p[a]>upper[a]-1e-4)return false;return true;}
int address(I i){return (i[0]*200+i[1])*40+i[2];}
int main(int argc,char** argv){
 if(argc!=2)return 2;std::ifstream in(argv[1],std::ios::binary);in.read((char*)camera.data(),24);in.read((char*)rotation.data(),72);
 std::vector<double> depth(640*480);std::vector<int32_t> labels(640*480);in.read((char*)depth.data(),depth.size()*8);in.read((char*)labels.data(),labels.size()*4);if(!in)return 3;
 std::vector<V> points;std::vector<int> owners;std::unordered_set<int> protect;
 for(int v=1;v<479;v+=2)for(int u=1;u<639;u+=2){
  int k=v*640+u,id=labels[k];double z=depth[k];if(id==-2||!std::isfinite(z)||z<.2||z>=10.)continue;
  V c={(u-320)*z/319.9348449707031,(v-240)*z/319.9348449707031,z},p=camera;
  for(int a=0;a<3;++a)for(int b=0;b<3;++b)p[a]+=rotation[3*a+b]*c[b];points.push_back(p);owners.push_back(id);
  if(id==-3||!inside(p)||norm(diff(p,camera))>4.5)continue;I i=index(p);protect.insert(address(i));
  if(id)for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int zz=-1;zz<=1;++zz){I j={i[0]+x,i[1]+y,i[2]+zz};if(inside(j))protect.insert(address(j));}
 }
 std::array<V,3> probes={V{1.95,-.15,.35},V{1.95,-.05,.25},V{1.95,-.05,.75}};
 std::cout<<"[";
 for(int mode=0;mode<1;++mode){bool skipEnd=false,earlyBreak=false;
  std::unordered_set<int> ends,traversed;int skipped=0,broken=0;
  for(auto p:points){
   V d=diff(p,camera);
   if(!inside(p)){double t=1e6;for(int a=0;a<3;++a)if(std::abs(d[a])>0){for(double edge:{origin[a],upper[a]}){double v=(edge-camera[a])/d[a];if(v>0&&v<t)t=v;}}for(int a=0;a<3;++a)p[a]=camera[a]+(t-.001)*d[a];}
   d=diff(p,camera);double length=norm(d);if(length>4.5)for(int a=0;a<3;++a)p[a]=camera[a]+d[a]*4.5/length;
   I k=index(p);int key=address(k);if(skipEnd&&ends.count(key)){++skipped;continue;}ends.insert(key);
   V a=p,b=camera;for(int j=0;j<3;++j){a[j]/=.1;b[j]/=.1;}RayCaster ray;ray.setInput(Eigen::Vector3d(a[0],a[1],a[2]),Eigen::Vector3d(b[0],b[1],b[2]));Eigen::Vector3d v;int guard=0;
   while(ray.step(v)){
    if(++guard>5000)return 4;V tmp={(v[0]+.5)*.1,(v[1]+.5)*.1,(v[2]+.5)*.1};I ix=index(tmp);if(!inside(ix))continue;int addr=address(ix);if(protect.count(addr))continue;
    if(earlyBreak&&traversed.count(addr)){++broken;break;}traversed.insert(addr);
   }
  }
  if(mode)std::cout<<",";std::cout<<"{\"mode\":"<<mode<<",\"visited\":"<<traversed.size()<<",\"skipped_ends\":"<<skipped<<",\"early_breaks\":"<<broken<<",\"probes\":[";
  for(int j=0;j<3;++j){if(j)std::cout<<",";int key=address(index(probes[j]));std::cout<<"{\"free_visited\":"<<(traversed.count(key)?"true":"false")<<",\"protected\":"<<(protect.count(key)?"true":"false")<<"}";}std::cout<<"]}";
 }
 std::cout<<"]\n";
}
