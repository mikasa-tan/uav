#include <onboard_detector/depth_clusters.h>
#include <cassert>
#include <iostream>
using namespace onboardDetector;
int main() {
  const int width=11,height=11,center=5*width+5;
  std::vector<PixelPoint> points={{{{0.,0.,1.}},center,1.,5},{{{-.02,0.,1.}},center-2,1.,3},{{{.02,0.,1.}},center+2,1.,7}};
  DepthResult input;input.labels.assign(width*height,-2);input.objects.resize(2);
  input.labels[center]=-1;input.labels[center-2]=input.labels[center+2]=1;
  auto good=input;recoverBoundary(good,points,width,height);assert(good.labels[center]==1);
  auto wall=input;wall.labels[center]=0;recoverBoundary(wall,points,width,height);assert(wall.labels[center]==0);
  auto ambiguous=input;ambiguous.labels[center+2]=2;recoverBoundary(ambiguous,points,width,height);assert(ambiguous.labels[center]==-1);
  auto behind=input;auto depth=points;depth[0].depth=1.2;depth[0].p[2]=1.2;
  recoverBoundary(behind,depth,width,height);assert(behind.labels[center]==-1);
  auto single=input;single.labels[center+2]=-1;recoverBoundary(single,points,width,height);assert(single.labels[center]==-1);
  std::cout<<"boundary ownership: supported, wall, conflicting IDs, depth edge, single support passed\n";
}
