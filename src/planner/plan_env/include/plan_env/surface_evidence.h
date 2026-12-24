#pragma once
#include <unordered_map>
#include <cstddef>
#include <stdexcept>
#include <sstream>
namespace plan_env {
// Unowned measured endpoints remain obstacles until observed free. Only stable
// plane inliers can enter the structural display; no TTL turns obstacles free.
class SurfaceEvidence {
  struct Cell {double first=0,last=0,last_miss=0;unsigned hits=0,misses=0;bool stable=false;};
  std::unordered_map<int,Cell> cells_;
public:
  std::string diagnostic(int address) const {
    auto it=cells_.find(address);if(it==cells_.end())return "null";
    const auto& c=it->second;std::ostringstream out;out.precision(15);
    out<<"{\"first\":"<<c.first<<",\"last_hit\":"<<c.last<<",\"last_miss\":"<<c.last_miss
       <<",\"misses\":"<<c.misses<<",\"stable\":"<<(c.stable?"true":"false")<<"}";return out.str();
  }
  void hit(int address,double stamp,bool plane){
    if(!cells_.count(address)&&cells_.size()>=1000000)throw std::length_error("surface_evidence_limit");
    auto& c=cells_[address];
    if(stamp>c.last){
      if(!plane){c.first=0;c.hits=0;}
      else {
        if(!c.first||stamp-c.last>.2){c.first=stamp;c.hits=0;}
        ++c.hits;
        if(stamp-c.first>=1.&&c.hits>=5)c.stable=true;
      }
      c.last=stamp;c.misses=0;
    }
  }
  bool occupied(int address) const{return cells_.count(address)>0;}
  bool stable(int address) const {auto it=cells_.find(address);return it!=cells_.end()&&it->second.stable;}
  void claimDynamic(int address){auto it=cells_.find(address);if(it!=cells_.end()&&!it->second.stable)cells_.erase(it);}
  void miss(int address,double stamp){auto it=cells_.find(address);if(it==cells_.end())return;
    auto& c=it->second;if(stamp>c.last&&stamp>c.last_miss){c.last_miss=stamp;if(++c.misses>=3)cells_.erase(it);}}
  void reset(int address){cells_.erase(address);}
  size_t size() const{return cells_.size();}
};
}
