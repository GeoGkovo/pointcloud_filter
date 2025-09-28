cmake_minimum_required(VERSION 3.8)
project(pointcloud_filter LANGUAGES CXX CUDA)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CUDA_ARCHITECTURES "native")

set(CUDA_TOOLKIT_ROOT_DIR "/usr/local/cuda")  # Update this path if needed


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(CUDA REQUIRED)
include_directories(${CUDA_INCLUDE_DIRS})

cuda_add_library(cuda_filter SHARED src/filter.cu)

add_executable(pointcloud_filter
 src/main.cpp
)
target_link_libraries(pointcloud_filter cuda_filter ${CUDA_LIBRARIES})

target_include_directories(cuda_filter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CUDA_INCLUDE_DIRS}
)


target_include_directories(pointcloud_filter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CUDA_INCLUDE_DIRS}
)
ament_target_dependencies(pointcloud_filter
  rclcpp
  sensor_msgs
  pcl_conversions
)

install(TARGETS pointcloud_filter cuda_filter
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
