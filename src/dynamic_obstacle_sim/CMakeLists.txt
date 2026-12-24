cmake_minimum_required(VERSION 3.0.2)
project(dynamic_obstacle_sim)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  message_generation
  rospy
  roscpp
  std_msgs
  std_srvs
  tf
  tf2_ros
  visualization_msgs
)

find_package(gazebo REQUIRED)
catkin_python_setup()
include_directories(${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_library(ego_truth_state SHARED src/gazebo_truth_state_plugin.cpp)
set_property(TARGET ego_truth_state PROPERTY CXX_STANDARD 14)
target_link_libraries(ego_truth_state ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_message_files(
  FILES
  DynamicObstacle.msg
  DynamicObstacleArray.msg
  PredictedObstacle.msg
  ObstaclePredictionArray.msg
  CollisionMonitorReport.msg
  CandidateReport.msg
  GazeboTruthState.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

add_dependencies(ego_truth_state ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

catkin_package(
  CATKIN_DEPENDS gazebo_msgs geometry_msgs message_runtime roscpp rospy std_msgs std_srvs tf tf2_ros visualization_msgs
)

catkin_install_python(
  PROGRAMS tools/check_visual_pipeline.py scripts/visual_depth_tracker.py scripts/gazebo_truth_bridge.py scripts/dynamic_obstacle_generator.py scripts/obstacle_frame_bridge.py scripts/obstacle_alignment_markers.py scripts/obstacle_cv_predictor.py scripts/dynamic_collision_monitor.py scripts/collision_monitor_fixture.py scripts/dynamic_candidate_refiner.py scripts/candidate_refiner_fixture.py tools/check_candidate_handover.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS ego_truth_state LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})

install(
  DIRECTORY config launch models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES requirements-candidate.txt STEP5_DYNAMIC_CANDIDATE_zh.md STEP6_STATIC_CANDIDATE_zh.md STEP6_SOURCE_RECOVERY_20261106_zh.md STEP6_STATIC_PRIOR_20261111_zh.md STEP6_TRUTH_20261113_zh.md PLANENV_zh.md CANDIDATE_HANDOVER_20261125_zh.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(PROGRAMS tools/analyze_rolling_planner.py tools/collect_runtime_context.py tools/check_step6_truth.py tools/frame_alignment_probe.py tools/check_step6_inputs.py tools/check_step6_geometry.py tools/check_step6_free_space.py tools/analyze_step6_geometry.py tools/perception_acceptance.sh tools/analyze_perception_bag.py tools/package_perception_results.py tools/check_depth_sequence.py tools/check_recorded_depth.py
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/tools
)
