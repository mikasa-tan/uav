#include <plan_manage/source_time_scaling.h>
#include <cassert>
#include <iostream>
using namespace ego_planner;
int main() {
  Eigen::MatrixXd p(3,9);
  p << 0,0,0,.2,.8,1.5,2,2,2,
       0,0,0,1,1.4,1,0,0,0,
       1.2,1.2,1.2,1.2,1.2,1.2,1.2,1.2,1.2;
  UniformBspline original(p,3,.1);
  const double scale=sourceTimeScale(original,1.,1.);
  assert(std::isfinite(scale) && scale>1.);
  UniformBspline slowed(p,3,.1*scale);
  for(int k=0;k<=500;++k) {
    const double t=original.getTimeSum()*k/500.;
    assert((original.evaluateDeBoorT(t)-slowed.evaluateDeBoorT(t*scale)).norm()<1e-10);
  }
  assert(slowed.getDerivative().getControlPoint().cwiseAbs().maxCoeff()<=1.);
  assert(slowed.getDerivative().getDerivative().getControlPoint().cwiseAbs().maxCoeff()<=1.);
  assert(!std::isfinite(sourceTimeScale(original,0.,1.)));
  assert(!std::isfinite(sourceTimeScale(original,1.,-1.)));
  assert(!std::isfinite(sourceTimeScale(original,NAN,1.)));
  std::cout << "PASS: unchanged geometry, bounded derivative control points, invalid limits rejected\n";
}
