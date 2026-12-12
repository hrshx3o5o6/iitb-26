cmake_minimum_required(VERSION 3.8)
project(resq_robot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# TODO: not yet implemented -- scaffold only.
# find_package(rosidl_default_generators REQUIRED) for resq_interfaces
# rosidl_generate_interfaces(...) for resq_interfaces msg/srv/action
# install(DIRECTORY ...) for launch/urdf/worlds/config in the other packages

ament_package()
