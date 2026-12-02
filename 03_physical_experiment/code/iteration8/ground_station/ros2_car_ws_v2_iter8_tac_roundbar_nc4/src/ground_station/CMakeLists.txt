cmake_minimum_required(VERSION 3.8)
project(ground_station)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(car_demo_common REQUIRED)

add_executable(controller_host src/controller_host.cpp)
add_executable(goal_host src/goal_host.cpp)
add_executable(keyboard src/keyboard.cpp)
add_executable(keyboard_drive src/keyboard_drive.cpp)
add_executable(keyboard_target src/keyboard_target.cpp)
add_executable(record_poses src/record_poses.cpp)
add_executable(record_vsafes src/record_vsafes.cpp)
# tick_host: 固定采样周期的全局节拍源(本副本新增, 见 tick_host.cpp 文件头)
add_executable(tick_host src/tick_host.cpp)

foreach(tgt controller_host goal_host keyboard keyboard_drive keyboard_target record_poses record_vsafes
            tick_host)
  ament_target_dependencies(${tgt} rclcpp geometry_msgs std_msgs car_demo_common)
endforeach()

install(TARGETS controller_host goal_host keyboard keyboard_drive keyboard_target record_poses record_vsafes
                tick_host
        DESTINATION lib/${PROJECT_NAME})

ament_package()
