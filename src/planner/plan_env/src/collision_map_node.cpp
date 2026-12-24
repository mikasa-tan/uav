#include "plan_env/grid_map.h"
int main(int argc,char** argv) {
  ros::init(argc,argv,"collision_map"); ros::NodeHandle node("~");
  try { GridMap map; map.initMap(node); ros::spin(); }
  catch(const std::exception& error) { ROS_FATAL("Collision map: %s",error.what()); return 1; }
  return 0;
}
