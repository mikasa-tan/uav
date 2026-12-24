#include <plan_env/raycast.h>
#include <cassert>
#include <set>
#include <array>
#include <iostream>
using Cell=std::array<int,3>;
Cell cell(const Eigen::Vector3d &p) {return {{int(floor(p.x())),int(floor(p.y())),int(floor(p.z()))}};}
std::set<Cell> trace(Eigen::Vector3d a,Eigen::Vector3d b) {
  RayCaster caster;caster.setInput(a,b);Eigen::Vector3d p;
  std::set<Cell> out;int steps=0;
  while(caster.step(p)) {assert(++steps<1000);out.insert(cell(p));}
  out.insert(cell(b));return out;
}
int main() {
  for(const auto &a: {Eigen::Vector3d(0.,0.,0.),Eigen::Vector3d(.2,-.8,.5),Eigen::Vector3d(3.9,2.1,-1.2)})
    for(const auto &b: {Eigen::Vector3d(-3.1,0.,0.),Eigen::Vector3d(.3,-4.2,.5),Eigen::Vector3d(-.2,.1,3.4),Eigen::Vector3d(4.1,4.3,4.9)}) {
      auto out=trace(a,b);
      for(int i=0;i<=10000;++i) assert(out.count(cell(a+(b-a)*(i/10000.))));
      std::vector<Eigen::Vector3d> vector_out;Eigen::Vector3d array_out[1000];int count=0;
      Raycast(a,b,{-100.,-100.,-100.},{100.,100.,100.},&vector_out);
      Raycast(a,b,{-100.,-100.,-100.},{100.,100.,100.},count,array_out);
      std::set<Cell> vector_cells,array_cells;
      for(const auto &p:vector_out)vector_cells.insert(cell(p));
      for(int i=0;i<count;++i)array_cells.insert(cell(array_out[i]));
      assert(vector_cells==out && array_cells==out);
    }
  // Two rays share a cell and then diverge: dedup may suppress writes, never traversal.
  auto first=trace({5.2,2.1,.2},{.1,.1,.1}),second=trace({5.2,2.8,.2},{.1,.1,.1});
  std::set<Cell> seen;int shared=0,unique_second=0;
  for(auto p:first)seen.insert(p);
  for(auto p:second) {if(seen.count(p)){++shared;continue;}seen.insert(p);++unique_second;}
  assert(shared>0 && unique_second>0);
  std::cout<<"raycast_continuity: continuous-direction, zero axes, negative coordinates and shared-ray traversal passed\n";
}
