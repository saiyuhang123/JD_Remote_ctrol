cmake_minimum_required(VERSION 3.8)
project(kybot_nav2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yhs_can_interfaces REQUIRED)

add_executable(kybot_cmd_vel_bridge src/kybot_cmd_vel_bridge.cpp)
target_include_directories(kybot_cmd_vel_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(kybot_cmd_vel_bridge PUBLIC cxx_std_17)
ament_target_dependencies(kybot_cmd_vel_bridge
  rclcpp
  geometry_msgs
  std_msgs
  yhs_can_interfaces
)

install(TARGETS kybot_cmd_vel_bridge
  DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/ptz_patrol
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kybot_cmd_vel_bridge test/test_kybot_cmd_vel_bridge.cpp)
  target_include_directories(test_kybot_cmd_vel_bridge PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_compile_features(test_kybot_cmd_vel_bridge PUBLIC cxx_std_17)
  ament_target_dependencies(test_kybot_cmd_vel_bridge
    rclcpp
    geometry_msgs
    std_msgs
    yhs_can_interfaces
  )
endif()

ament_package()
