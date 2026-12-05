cmake_minimum_required(VERSION 3.8)
project(bvp_navigation)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Default to an optimized build: without optimization the solvers are ~65x slower,
# so Gauss-Seidel does far fewer iterations within gs_max_time_s.
# Use --cmake-args -DCMAKE_BUILD_TYPE=Debug to debug.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(navigation 
              src/navigation.cpp
              src/potential_field_solver.cpp)

add_executable(exploration 
              src/exploration.cpp
              src/potential_field_solver.cpp)

add_executable(teste
              test/testes.cpp
              src/potential_field_solver.cpp)

add_executable(teste2
              test/testes2.cpp
              src/potential_field_solver.cpp)

ament_target_dependencies(navigation  
                          rclcpp 
                          geometry_msgs 
                          nav_msgs
                          sensor_msgs
                          tf2
                          tf2_ros
                          tf2_geometry_msgs)

ament_target_dependencies(exploration  
                          rclcpp 
                          geometry_msgs 
                          nav_msgs
                          sensor_msgs
                          tf2
                          tf2_ros
                          tf2_geometry_msgs
                          std_srvs)

target_link_libraries(navigation Eigen3::Eigen)
target_link_libraries(exploration Eigen3::Eigen)
target_link_libraries(teste Eigen3::Eigen ${OpenCV_LIBS})
target_link_libraries(teste2 Eigen3::Eigen ${OpenCV_LIBS})

target_include_directories(navigation PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_include_directories(exploration PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_include_directories(teste PRIVATE ${CMAKE_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
target_include_directories(teste2 PRIVATE ${CMAKE_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})

install(TARGETS
  navigation
  exploration
  teste
  teste2
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

set(_resource_dirs
  launch
  config
  .rviz2
  models
)

install(DIRECTORY
  ${_resource_dirs}
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_solver
                  test/test_solver.cpp
                  src/potential_field_solver.cpp
                  TIMEOUT 300)
  target_include_directories(test_solver PRIVATE ${CMAKE_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_solver Eigen3::Eigen ${OpenCV_LIBS})
  target_compile_definitions(test_solver PRIVATE TEST_DIR="${CMAKE_SOURCE_DIR}/test")
endif()

ament_package()
