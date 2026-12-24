#include <plan_env/object_occupancy.h>
#include <plan_env/voxel_snapshot_policy.h>
#include <plan_env/occupancy_inflation.h>
#include <plan_env/surface_evidence.h>
#include <cassert>
#include <iostream>
int main() {
  plan_env::ObjectOccupancy objects;
  objects.hit(10,1); objects.hit(11,1); objects.hit(11,2);
  assert(objects.remove(1)==2);
  assert(!objects.occupied(10) && objects.occupied(11));
  // Removing a dynamic owner does not change independent background evidence.
  const double wall_log_odds=2.;
  objects.remove(2);
  assert(plan_env_snapshot::classify(wall_log_odds,-2.,1.4,objects.occupied(11))==100);
  assert(plan_env_snapshot::classify(-2.01,-2.,1.4,objects.occupied(10))==-1);
  objects.hit(12,3); objects.reset(12);
  assert(!objects.occupied(12) && objects.remove(3)==0);
  for(int i=0;i<10000;++i) { objects.hit(i,4); objects.hit(i,5); }
  assert(objects.remove(4)==10000);
  assert(objects.occupied(9999));
  objects.clear(); assert(!objects.occupied(9999));
  uint64_t cleaned=0, restored=0;
  objects.hit(10,1); objects.hit(11,1); objects.hit(11,2);
  objects.setDynamic({1},cleaned,restored);
  assert(!objects.occupied(10) && objects.occupied(11));
  assert(cleaned==2 && restored==0);
  objects.hit(12,1);  // A confirmed dynamic endpoint is never stored in the static map.
  assert(!objects.occupied(12));
  objects.reset(10);
  objects.setDynamic({},cleaned,restored);
  assert(!objects.occupied(10) && objects.occupied(11) && !objects.occupied(12));
  assert(cleaned==2 && restored==0);
  objects.setDynamic({},cleaned,restored);
  assert(restored==0);
  plan_env::SurfaceEvidence surfaces;
  for(int i=0;i<15;++i){surfaces.hit(200,10+i*.1,true);surfaces.hit(201,10+i*.1,false);}
  assert(surfaces.stable(200)&&surfaces.occupied(201)&&!surfaces.stable(201));
  surfaces.hit(201,11.5,true);assert(!surfaces.stable(201));
  surfaces.claimDynamic(200);surfaces.claimDynamic(201);
  assert(surfaces.stable(200)&&!surfaces.occupied(201)); // independent wall remains
  surfaces.miss(200,12.);surfaces.miss(200,12.);assert(surfaces.stable(200));
  surfaces.miss(200,12.1);surfaces.miss(200,12.2);assert(!surfaces.occupied(200));
  objects.hit(202,100);objects.setStationary({100});assert(objects.staticOccupied(202));
  objects.setDynamic({100},cleaned,restored);assert(!objects.occupied(202));
  objects.hit(13,1); // Even a delayed hit from a previously removed owner stays excluded.
  assert(!objects.occupied(13));
  objects.collectHistory({100});
  assert(!objects.dynamic(1)&&objects.dynamic(100));
  assert(!objects.occupied(13)); // Collection itself never restores a contribution.
  assert(plan_env_snapshot::classify(wall_log_odds,-2.,1.4,objects.occupied(11))==100);
  objects.clear();
  std::vector<char> inflated(7*7*3);
  auto index=[](int x,int y,int z){ return (x*7+y)*3+z; };
  objects.hit(index(1,3,1),1); objects.hit(index(3,3,1),2);
  plan_env::rebuildInflation(inflated,7,7,3,1,[&](int i){return objects.occupied(i);});
  assert(inflated[index(0,3,1)] && inflated[index(2,3,1)]);
  objects.remove(1);
  plan_env::rebuildInflation(inflated,7,7,3,1,[&](int i){return objects.occupied(i);});
  assert(!inflated[index(0,3,1)] && inflated[index(2,3,1)]);
  objects.clear(); objects.hit(index(0,0,0),3);
  plan_env::rebuildInflation(inflated,7,7,3,1,[&](int i){return objects.occupied(i);});
  assert(inflated[index(1,1,1)] && !inflated[index(0,6,0)]);
  objects.setDynamic({3},cleaned,restored);
  plan_env::rebuildInflation(inflated,7,7,3,1,[&](int i){return objects.occupied(i);});
  assert(!inflated[index(1,1,1)]);
  objects.setDynamic({},cleaned,restored);
  plan_env::rebuildInflation(inflated,7,7,3,1,[&](int i){return objects.occupied(i);});
  assert(!inflated[index(1,1,1)]);
  // Repeated crossings must not reintroduce old trail voxels after prediction loss.
  for (uint32_t id=10;id<60;++id) {
    objects.hit(100,id); objects.setDynamic({id},cleaned,restored);
    objects.hit(101,id); objects.setDynamic({},cleaned,restored);
    assert(!objects.occupied(100) && !objects.occupied(101));
  }
  assert(restored==0);
  std::cout << "object occupancy: overlap, wall preservation, permanent dynamic removal, repeated crossings and inflation passed\n";
}
