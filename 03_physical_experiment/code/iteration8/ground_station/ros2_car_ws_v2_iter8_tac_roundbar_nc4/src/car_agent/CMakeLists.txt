cmake_minimum_required(VERSION 3.8)
project(car_agent)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(car_demo_common REQUIRED)

add_executable(car_agent src/car_agent.cpp)
ament_target_dependencies(car_agent rclcpp geometry_msgs std_msgs car_demo_common)

install(TARGETS car_agent DESTINATION lib/${PROJECT_NAME})

ament_package()
