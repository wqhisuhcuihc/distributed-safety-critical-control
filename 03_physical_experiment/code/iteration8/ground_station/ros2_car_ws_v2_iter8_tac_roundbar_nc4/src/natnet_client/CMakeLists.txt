cmake_minimum_required(VERSION 3.8)
project(natnet_client)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(NATNET_SDK_PATH "${CMAKE_CURRENT_SOURCE_DIR}/natnet_sdk")

add_library(natnet SHARED IMPORTED)
set_target_properties(natnet PROPERTIES
  IMPORTED_LOCATION "${NATNET_SDK_PATH}/lib/libNatNet.so"
  INTERFACE_INCLUDE_DIRECTORIES "${NATNET_SDK_PATH}/include"
)

add_executable(natnet_node src/natnet_client_node.cpp)
target_link_libraries(natnet_node 
  natnet
)
ament_target_dependencies(natnet_node 
  rclcpp
  geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS natnet_node DESTINATION lib/${PROJECT_NAME})
install(FILES ${NATNET_SDK_PATH}/lib/libNatNet.so DESTINATION lib)

ament_package()
