cmake_minimum_required(VERSION 3.0.2)
project(zedxone_ros_wrapper)

## Compile as C++14
add_definitions(-std=c++14)

###########
## Find required packages
###########

## Find catkin (ROS build system)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  image_transport
  camera_info_manager
  std_srvs
)

## Find ZED SDK
find_package(ZED 4 REQUIRED)

## Find CUDA (required by ZED SDK)
find_package(CUDA REQUIRED)

## Find OpenCV (for image handling)
find_package(OpenCV REQUIRED)

###########
## catkin configuration
###########
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp sensor_msgs image_transport camera_info_manager std_srvs
)

###########
## Build
###########

## Specify where to find header files
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${ZED_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

## Specify where to find libraries
link_directories(
  ${ZED_LIBRARY_DIR}
  ${CUDA_LIBRARY_DIRS}
  ${OpenCV_LIBRARY_DIRS}
)

## Create a library from our wrapper code
add_library(${PROJECT_NAME}
  src/zedxone_wrapper.cpp
)

## Link the library with required libraries
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${ZED_LIBRARIES}
  ${CUDA_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

## Create the executable node
add_executable(zedxone_node src/zedxone_node.cpp)

## Link the executable with our library and other libraries
target_link_libraries(zedxone_node
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

###########
## Install
###########

## Install executables
install(TARGETS zedxone_node ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Install header files
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.hpp"
)

## Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

## Install config files
install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
