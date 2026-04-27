cmake_minimum_required(VERSION 3.8)
project(roboticarts_pad)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)


add_executable(roboticarts_pad_node
  src/roboticarts_pad_node.cpp 
  src/roboticarts_pad.cpp
)

ament_target_dependencies(roboticarts_pad_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
)

if(BUILD_TESTING)

endif()

install(TARGETS
  roboticarts_pad_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
