cmake_minimum_required(VERSION 3.8)
project(car_demo_common)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)

ament_export_include_directories(include)
ament_export_dependencies(geometry_msgs)

install(DIRECTORY include/ DESTINATION include)

ament_package()
