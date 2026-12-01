cmake_minimum_required(VERSION 3.8)
project(wit_ros2_imu)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(imu_msg REQUIRED)

add_executable(wit_ros2_imu
  src/serial_port.cpp
  src/wit_ros2_imu_node.cpp
)
target_include_directories(wit_ros2_imu PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(wit_ros2_imu PUBLIC cxx_std_17)
ament_target_dependencies(wit_ros2_imu
  rclcpp
  sensor_msgs
  imu_msg
)

install(TARGETS wit_ros2_imu
  DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_wit_imu_core test/test_wit_imu_core.cpp)
  target_include_directories(test_wit_imu_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_compile_features(test_wit_imu_core PUBLIC cxx_std_17)
  ament_target_dependencies(test_wit_imu_core
    rclcpp
    sensor_msgs
    imu_msg
  )
endif()

ament_package()
