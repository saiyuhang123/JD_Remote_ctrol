cmake_minimum_required(VERSION 3.8)
project(kybot_msgs)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

## Find ROS2 ament build system
find_package(ament_cmake REQUIRED)

## Find message/service/action generation tools
find_package(rosidl_default_generators REQUIRED)

## Find dependencies referenced by .msg/.srv/.action fields
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

###################################
## Declare ROS2 interfaces       ##
###################################

rosidl_generate_interfaces(${PROJECT_NAME}
  # Messages
  "msg/NeckAngle.msg"
  "msg/Velocities.msg"
  "msg/KybotBmsStatus.msg"
  "msg/KybotRCStatus.msg"
  "msg/Custom.msg"
  "msg/Skeleton.msg"
  "msg/Joint.msg"
  "msg/ArPose.msg"
  "msg/Sonar.msg"
  "msg/BoundingBox.msg"
  "msg/BoundingBoxes.msg"
  "msg/CamBase.msg"
  # Services
  "srv/SetRelativeMove.srv"
  "srv/Neck.srv"
  "srv/Track.srv"
  "srv/SetCharge.srv"
  "srv/NavGoal.srv"
  "srv/ArPick.srv"
  "srv/ArPlace.srv"
  "srv/PickMarker.srv"
  "srv/GotoPosition.srv"
  "srv/StandardMode.srv"
  "srv/YtCtr.srv"
  "srv/PickAndPlace.srv"
  "srv/YoloPick.srv"
  "srv/YoloPlace.srv"
  # Actions
  "action/Center.action"
  # External package types referenced in .msg/.srv/.action fields
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

#############
## Install ##
#############

install(DIRECTORY
  msg/
  srv/
  action/
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
