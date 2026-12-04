cmake_minimum_required(VERSION 3.10)
project(rm_auto_aim_core)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Werror)

find_package(ament_cmake_auto REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/ballistic_aim_solver.cpp
  src/pnp_solver.cpp
  src/target_estimator.cpp
)

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  ${OpenCV_LIBS}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pnp_solver test/test_pnp_solver.cpp)
  target_link_libraries(test_pnp_solver ${PROJECT_NAME})
  ament_add_gtest(test_target_estimator test/test_target_estimator.cpp)
  target_link_libraries(test_target_estimator ${PROJECT_NAME})
  ament_add_gtest(test_ballistic_aim_solver test/test_ballistic_aim_solver.cpp)
  target_link_libraries(test_ballistic_aim_solver ${PROJECT_NAME})
endif()

ament_auto_package()
