#pragma once
#include <cstdint>
#include <cstddef>
#include <unordered_map>
#include <unordered_set>
#include <sstream>

namespace plan_env {
// Background log odds live separately: removing an owner cannot erase a wall.
class ObjectOccupancy {
  std::unordered_map<int, std::unordered_set<uint32_t>> cells_;
  std::unordered_map<uint32_t, std::unordered_set<int>> owners_;
  std::unordered_set<uint32_t> dynamic_;
  std::unordered_set<uint32_t> stationary_;
public:
  std::string diagnostic(int address) const {
    std::ostringstream out;out<<"[";auto it=cells_.find(address);bool first=true;
    if(it!=cells_.end())for(auto id:it->second){if(!first)out<<",";out<<id;first=false;}
    out<<"]";return out.str();
  }
  void setStationary(const std::unordered_set<uint32_t>& ids){stationary_=ids;}
  bool dynamic(uint32_t id) const{return dynamic_.count(id)>0;}
  bool staticOccupied(int cell) const {
    auto it=cells_.find(cell);if(it==cells_.end())return false;
    for(auto id:it->second)if(stationary_.count(id))return true;
    return false;
  }
  void hit(int cell, uint32_t id) {
    if (dynamic_.count(id)) return; // Confirmed moving surfaces never enter static occupancy.
    cells_[cell].insert(id);
    owners_[id].insert(cell);
  }
  bool occupied(int cell) const {
    auto c = cells_.find(cell);
    if (c == cells_.end()) return false;
    return !c->second.empty();
  }
  // Remove only this object's measured contributions. Independent background and
  // overlapping owners remain intact. Loss of prediction must not resurrect trails.
  void setDynamic(const std::unordered_set<uint32_t>& ids,
                  uint64_t& cleaned, uint64_t& restored) {
    for (auto id : ids) cleaned += remove(id);
    dynamic_.insert(ids.begin(),ids.end());
    (void)restored; // Kept in VoxelMap for compatibility; version 3 never restores.
  }
  // Caller must first validate that pixel owners belong to current live tracks.
  void collectHistory(const std::unordered_set<uint32_t>& retained) {
    for(auto it=dynamic_.begin();it!=dynamic_.end();)
      if(!retained.count(*it)&&!owners_.count(*it))it=dynamic_.erase(it);else ++it;
  }
  size_t remove(uint32_t id) {
    auto it = owners_.find(id);
    if (it == owners_.end()) return 0;
    size_t count = it->second.size();
    for (int cell : it->second) {
      auto c = cells_.find(cell);
      c->second.erase(id);
      if (c->second.empty()) cells_.erase(c);
    }
    owners_.erase(it);
    return count;
  }
  void reset(int cell) {
    auto c = cells_.find(cell);
    if (c == cells_.end()) return;
    for (auto id : c->second) {
      auto o = owners_.find(id);
      o->second.erase(cell);
      if (o->second.empty()) owners_.erase(o);
    }
    cells_.erase(c);
  }
  void clear() { cells_.clear(); owners_.clear(); dynamic_.clear(); stationary_.clear(); }
};
}
