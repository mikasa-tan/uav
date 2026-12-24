cmake_minimum_required(VERSION 3.0.2)
project(proposal_a_gazebo_env)
find_package(catkin REQUIRED)
catkin_package()
install(DIRECTORY launch worlds config docs
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
