cmake_minimum_required(VERSION 3.8)
project(fake_mocap)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(car_demo_common REQUIRED)

add_executable(fake_mocap src/fake_mocap.cpp)
ament_target_dependencies(fake_mocap rclcpp geometry_msgs std_msgs car_demo_common)

install(TARGETS fake_mocap DESTINATION lib/${PROJECT_NAME})

ament_package()
