#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <random>
#include <vector>
#include <cassert>
using V=std::vector<char>;
using C=std::chrono::steady_clock;
void legacy(const V& in,V& out,int nx,int ny,int nz,int r){
 std::fill(out.begin(),out.end(),0);
 for(int x=0;x<nx;++x)for(int y=0;y<ny;++y)for(int z=0;z<nz;++z){
  if(!in[(x*ny+y)*nz+z])continue;
  for(int a=std::max(0,x-r);a<=std::min(nx-1,x+r);++a)for(int b=std::max(0,y-r);b<=std::min(ny-1,y+r);++b)for(int c=std::max(0,z-r);c<=std::min(nz-1,z+r);++c)out[(a*ny+b)*nz+c]=1;
 }
}
void line(const V& in,V& out,int base,int n,int stride,int r){
 int sum=0;for(int j=0;j<std::min(n,r+1);++j)sum+=in[base+j*stride]!=0;
 for(int i=0;i<n;++i){out[base+i*stride]=sum>0; if(i-r>=0)sum-=in[base+(i-r)*stride]!=0;if(i+r+1<n)sum+=in[base+(i+r+1)*stride]!=0;}
}
void separable(const V& in,V& out,V& a,V& b,int nx,int ny,int nz,int r){
 for(int x=0;x<nx;++x)for(int y=0;y<ny;++y)line(in,a,(x*ny+y)*nz,nz,1,r);
 for(int x=0;x<nx;++x)for(int z=0;z<nz;++z)line(a,b,x*ny*nz+z,ny,nz,r);
 // contiguous inner yz accesses; x window with per-column counts.
 std::vector<int> counts(ny*nz,0); const int stride=ny*nz;
 for(int x=0;x<std::min(nx,r+1);++x)for(int i=0;i<stride;++i)counts[i]+=b[x*stride+i]!=0;
 for(int x=0;x<nx;++x){for(int i=0;i<stride;++i)out[x*stride+i]=counts[i]>0;
 if(x-r>=0)for(int i=0;i<stride;++i)counts[i]-=b[(x-r)*stride+i]!=0;
 if(x+r+1<nx)for(int i=0;i<stride;++i)counts[i]+=b[(x+r+1)*stride+i]!=0;}
}
int main(){std::mt19937 gen(20261211);for(int trial=0;trial<100;++trial){int x=1+gen()%19,y=1+gen()%17,z=1+gen()%13,r=gen()%9;V a(x*y*z),b(a.size()),c(a.size()),d(a.size()),e(a.size());for(auto &v:a)v=(gen()%100<12);legacy(a,b,x,y,z,r);separable(a,c,d,e,x,y,z,r);assert(b==c);}std::cout<<"100 randomized cases exact\n";
 int x=240,y=200,z=40,r=5,N=x*y*z;V a(N),b(N),c(N),d(N),e(N);
 for(int n:{1000,10000,40000,100000}){std::fill(a.begin(),a.end(),0);int count=0;while(count<n){auto i=gen()%N;if(!a[i]){a[i]=1;++count;}}std::vector<double> old,neo;for(int i=0;i<6;++i){auto t=C::now();legacy(a,b,x,y,z,r);auto t2=C::now();separable(a,c,d,e,x,y,z,r);auto t3=C::now();assert(b==c);if(i){old.push_back(std::chrono::duration<double,std::milli>(t2-t).count());neo.push_back(std::chrono::duration<double,std::milli>(t3-t2).count());}}std::sort(old.begin(),old.end());std::sort(neo.begin(),neo.end());std::cout<<n<<" occupied: legacy "<<old[2]<<" ms, separable "<<neo[2]<<" ms, exact\n";}}
