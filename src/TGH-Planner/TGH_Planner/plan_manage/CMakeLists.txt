cmake_minimum_required(VERSION 2.8.3)
project(plan_manage)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(Eigen3 3.1.0 REQUIRED)
find_package(PCL 1.7 REQUIRED)
# find_package(glog REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  plan_env
  path_searching
  bspline
  bspline_opt
  traj_utils
  message_generation
  cv_bridge
  rosparam
  common_srvs
  dynavoro
  dpcbf
)

# Generate messages in the 'msg' folder
add_message_files(
  FILES
  Bspline.msg
  TimePlan.msg
  )
  
# Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

# catkin_package(CATKIN_DEPENDS message_runtime)
catkin_package(
 INCLUDE_DIRS include
 CATKIN_DEPENDS plan_env path_searching bspline bspline_opt traj_utils message_runtime dynavoro dpcbf std_msgs geometry_msgs nav_msgs
#  DEPENDS system_lib
)

include_directories(
  include
  "/src/topo_test/rviz_subscriber.h"
  SYSTEM
  ${catkin_INCLUDE_DIRS} ${PROJECT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)


add_executable(fast_planner_node
  src/fast_planner_node.cpp 
  src/kino_replan_fsm.cpp
  src/topo_replan_fsm.cpp
  src/planner_manager.cpp
  src/spacetime.cpp
  src/traffic.cpp
  )
add_dependencies(fast_planner_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(fast_planner_node 
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBS}
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  # glog::glog
  )

add_executable(traj_server src/traj_server.cpp)
target_link_libraries(traj_server ${catkin_LIBRARIES})
add_dependencies(traj_server ${${PROJECT_NAME}_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(spacetime_test test/spacetime_test.cpp src/spacetime.cpp)
  if(TARGET spacetime_test)
    target_link_libraries(spacetime_test ${catkin_LIBRARIES} Eigen3::Eigen)
  endif()
  add_rostest_gtest(traffic_hold_test test/traffic_hold.test
    test/traffic_hold_test.cpp src/traffic.cpp src/spacetime.cpp)
  if(TARGET traffic_hold_test)
    add_dependencies(traffic_hold_test ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
    target_link_libraries(traffic_hold_test ${catkin_LIBRARIES} Eigen3::Eigen)
  endif()
endif()
