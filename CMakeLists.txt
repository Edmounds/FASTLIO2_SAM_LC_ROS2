cmake_minimum_required(VERSION 3.8)
project(fastlio_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-O3 -pthread -fexceptions)

message(STATUS "Current CPU architecture: ${CMAKE_SYSTEM_PROCESSOR}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)")
  add_definitions(-DMP_EN)
  add_definitions(-DMP_PROC_NUM=2)
  message(STATUS "core for MP: 2 (fixed to match original 4-core host)")
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

find_package(OpenMP QUIET)
if(OpenMP_CXX_FOUND)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SlamReLoc.srv"
  "srv/SaveMap.srv"
  "srv/MapConvert.srv"
  "srv/SlamHold.srv"
  "srv/SlamStart.srv"
  "srv/SlamRelocCheck.srv"
)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
)

set(COMMON_SRC src/commons.cpp)
set(KDTREE_SRC include/ikd-Tree/ikd_Tree.cpp)
set(LIOBUILDER_SRC_LIST src/lio_builder/imu_processor.cpp src/lio_builder/lio_builder.cpp)
set(ICPLOCALIZER_SRC src/localizer/icp_localizer.cpp)
set(SRC_LIST ${COMMON_SRC} ${KDTREE_SRC} ${LIOBUILDER_SRC_LIST} ${ICPLOCALIZER_SRC})

set(ROS_DEPS
  rclcpp
  std_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_eigen
  pcl_conversions
  livox_ros_driver2
)

rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")

add_library(fastlio_core STATIC ${SRC_LIST})
ament_target_dependencies(fastlio_core ${ROS_DEPS})

add_executable(map_builder_node src/map_builder_node.cpp)
ament_target_dependencies(map_builder_node ${ROS_DEPS})
target_link_libraries(map_builder_node
  fastlio_core
  "${cpp_typesupport_target}"
  ${PCL_LIBRARIES}
  gtsam
)

add_executable(localizer_node src/localizer_node.cpp)
ament_target_dependencies(localizer_node ${ROS_DEPS})
target_link_libraries(localizer_node
  fastlio_core
  "${cpp_typesupport_target}"
  ${PCL_LIBRARIES}
)

add_executable(temp_node src/temp_node.cpp)
ament_target_dependencies(temp_node ${ROS_DEPS})
target_link_libraries(temp_node
  fastlio_core
  ${PCL_LIBRARIES}
)

add_executable(pose_logger_node src/pose_logger_node.cpp)
ament_target_dependencies(pose_logger_node
  rclcpp
  nav_msgs
)

install(TARGETS
  map_builder_node
  localizer_node
  temp_node
  pose_logger_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
