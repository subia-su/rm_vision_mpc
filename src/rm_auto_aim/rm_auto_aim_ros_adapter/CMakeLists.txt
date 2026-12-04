cmake_minimum_required(VERSION 3.10)
project(rm_auto_aim_ros_adapter)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Werror)

find_package(ament_cmake_auto REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/messages.cpp
)
target_link_libraries(${PROJECT_NAME} Eigen3::Eigen ${OpenCV_LIBS})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ros_adapter test/test_ros_adapter.cpp)
  target_link_libraries(test_ros_adapter ${PROJECT_NAME})
endif()

ament_auto_package()
