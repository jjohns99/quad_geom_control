cmake_minimum_required(VERSION 2.8.3)
project(geom_ctrl)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rosflight_msgs
  std_msgs
  geometry_msgs
  nav_msgs
  rosbag
  roslib
  message_generation
)

find_package(Eigen3 REQUIRED)

add_message_files(FILES TrajCmd.msg)

generate_messages(DEPENDENCIES geometry_msgs)

catkin_package(
  INCLUDE_DIRS include ${EIGEN3_INCLUDE_DIRS}
  CATKIN_DEPENDS roscpp eigen_conversions rosflight_msgs 
    std_msgs geometry_msgs nav_msgs roslib message_runtime
  DEPENDS EIGEN3
)

###########
## Build ##
###########

include_directories(include 
  ${EIGEN3_INCLUDE_DIRS} 
  ${catkin_INCLUDE_DIRS}
  )
message (STATUS "catkin include dirs" ${catkin_INCLUDE_DIRS})

## Declare cpp executables
add_executable(geom_ctrl
  src/geometric_control_node.cpp
  src/geometric_control.cpp
  include/geometric_control_node.h
  include/geometric_control.h
  include/state.h
  include/utils.h
  src/utils.cpp
  include/trajectory_state.h
  include/trajectory_generator.h
  src/trajectory_generator.cpp)
add_dependencies(geom_ctrl ${catkin_EXPORTED_TARGETS})
target_link_libraries(geom_ctrl ${catkin_LIBRARIES})