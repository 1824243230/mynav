cmake_minimum_required(VERSION 3.10)
project(dpcbf)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Eigen3 REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  car_msgs geometry_msgs message_generation nav_msgs roscpp std_msgs visualization_msgs
)

add_message_files(FILES Obstacle.msg ObstacleArray.msg Forecast.msg FilterStatus.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(INCLUDE_DIRS include LIBRARIES dpcbf_core
  CATKIN_DEPENDS message_runtime std_msgs DEPENDS EIGEN3)

include_directories(include ${catkin_INCLUDE_DIRS})
add_library(dpcbf_core src/filter.cpp)
target_link_libraries(dpcbf_core Eigen3::Eigen)
add_executable(dpcbf_node src/dpcbf_node.cpp)
add_dependencies(dpcbf_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(dpcbf_node dpcbf_core ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS scripts/crossing_demo.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS dpcbf_node dpcbf_core
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY include/dpcbf/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_nosetests(tests/test_patrol.py DEPENDENCIES ${PROJECT_NAME}_generate_messages_py)
  catkin_add_gtest(dpcbf_test tests/filter_test.cpp)
  if(TARGET dpcbf_test)
    target_link_libraries(dpcbf_test dpcbf_core)
  endif()
  add_rostest(tests/filter.test DEPENDENCIES dpcbf_node ${PROJECT_NAME}_generate_messages_py)
endif()
