#pragma once
#include <algorithm>
#include <vector>

namespace plan_env {
// Complete rebuild preserves overlapping static halos after an owner is removed.
template<class Occupied>
void rebuildInflation(std::vector<char>& output, int nx, int ny, int nz, int step, Occupied occupied) {
  std::fill(output.begin(),output.end(),0);
  for (int x=0;x<nx;++x) for (int y=0;y<ny;++y) for (int z=0;z<nz;++z) {
    if (!occupied((x*ny+y)*nz+z)) continue;
    for (int a=std::max(0,x-step);a<=std::min(nx-1,x+step);++a)
      for (int b=std::max(0,y-step);b<=std::min(ny-1,y+step);++b)
        for (int c=std::max(0,z-step);c<=std::min(nz-1,z+step);++c)
          output[(a*ny+b)*nz+c]=1;
  }
}
}
