// Offline GridMap::getInflateOccupancy lookup over an exported C++ mask.
// No ROS process or live map is queried; -2 means outside the recorded crop.
#include <cmath>
#include <fstream>
#include <iostream>
#include <vector>
int main(int argc, char** argv) {
  if (argc != 4) return 2;
  std::ifstream meta(argv[1]), mask(argv[2],std::ios::binary), queries(argv[3]);
  double origin[3], resolution, low[3], high[3]; int shape[3];
  for (auto& v:origin) meta>>v;
  for (auto& v:shape) meta>>v;
  meta>>resolution;
  for (auto& v:low) meta>>v;
  for (auto& v:high) meta>>v;
  if (!meta || !mask || !queries || !std::isfinite(resolution) || resolution<=0) return 3;
  size_t count=1;
  for(int n:shape) { if(n<=0 || n>2000) return 3; count*=size_t(n); }
  if(count>2000000) return 3;
  std::vector<unsigned char> cells(count);
  mask.read(reinterpret_cast<char*>(cells.data()),count);
  if(size_t(mask.gcount())!=count) return 4;
  double p[3];
  while(queries>>p[0]>>p[1]>>p[2]) {
    int index[3], result=0;
    for(int a=0;a<3;++a) {
      if(!std::isfinite(p[a]) || p[a]<low[a]+1e-4 || p[a]>high[a]-1e-4) result=-1;
    }
    if(!result) for(int a=0;a<3;++a) {
      const double value=std::floor((p[a]-low[a])/resolution)-std::round((origin[a]-low[a])/resolution);
      if(value<0 || value>=shape[a]) {result=-2;break;}
      index[a]=int(value);
    }
    if(!result) result=cells[(index[0]*shape[1]+index[1])*shape[2]+index[2]] ? 1:0;
    std::cout<<result<<'\n';
  }
  return queries.eof()?0:5;
}
