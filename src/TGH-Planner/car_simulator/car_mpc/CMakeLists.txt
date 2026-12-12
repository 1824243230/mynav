cmake_minimum_required(VERSION 3.0.2)
project(car_mpc)

add_compile_options(-std=c++17)
set(CMAKE_BUILD_TYPE "Release")

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  add_definitions(-DDEBUG_MODE)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O0 -Wall")
else()
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O3 -Wall")
endif()

find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  nodelet
  car_msgs
  bspline
  pluginlib
  std_msgs
  tf
)

catkin_package(
  INCLUDE_DIRS include ${EIGEN3_INCLUDE_DIR}
  CATKIN_DEPENDS roscpp nodelet car_msgs bspline pluginlib std_msgs tf
  DEPENDS EIGEN3
)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}_nodelet
  src/${PROJECT_NAME}_nodelet.cpp
)

target_link_libraries(${PROJECT_NAME}_nodelet
  ${catkin_LIBRARIES}
  osqp::osqp 
)

add_dependencies(${PROJECT_NAME}_nodelet
  ${catkin_EXPORTED_TARGETS}
)
# car_mpc consumes plan_manage/Bspline.h, but does not link planner internals.
if(TARGET plan_manage_generate_messages_cpp)
  add_dependencies(${PROJECT_NAME}_nodelet plan_manage_generate_messages_cpp)
endif()

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(car_mpc_safety_test test/command_safety_test.cpp)
  if(TARGET car_mpc_safety_test)
    target_link_libraries(car_mpc_safety_test osqp::osqp)
  endif()
endif()
