cmake_minimum_required(VERSION 3.0.2)
project(ego_px4_static_bridge)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS
  scripts/state_camera_bridge.py scripts/offboard_bridge.py scripts/capture_camera.py scripts/mission_panel.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES QUICKSTART_zh.md README_zh.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
