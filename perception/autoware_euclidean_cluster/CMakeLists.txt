cmake_minimum_required(VERSION 3.18)
project(autoware_euclidean_cluster)

# C-Car CUDA kernels are compiled from source, independently of TensorRT.
# Match the field GPU by default. Override -DCMAKE_CUDA_ARCHITECTURES for
# other devices. Define the CUDA object before autoware_package() applies
# C++-only warning flags to avoid passing them to nvcc.
find_package(CUDAToolkit 12.8 REQUIRED)
if(NOT CMAKE_CUDA_COMPILER AND NOT DEFINED ENV{CUDACXX})
  set(CMAKE_CUDA_COMPILER "${CUDAToolkit_NVCC_EXECUTABLE}" CACHE FILEPATH "CUDA compiler")
endif()
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES AND NOT DEFINED ENV{CUDAARCHS})
  set(CMAKE_CUDA_ARCHITECTURES 89 CACHE STRING "CUDA architectures for C-Car")
endif()
enable_language(CUDA)
add_library(${PROJECT_NAME}_cuda OBJECT lib/cuda/cluster.cu)
set_target_properties(${PROJECT_NAME}_cuda PROPERTIES
  CUDA_STANDARD 17
  CUDA_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON
)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(PCL REQUIRED)

include_directories(
  include
  SYSTEM
  ${PCL_COMMON_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

ament_auto_add_library(${PROJECT_NAME}_lib SHARED
  lib/euclidean_cluster.cpp
  lib/voxel_grid_based_euclidean_cluster.cpp
  lib/utils.cpp
)

target_sources(${PROJECT_NAME}_lib PRIVATE $<TARGET_OBJECTS:${PROJECT_NAME}_cuda>)
target_include_directories(${PROJECT_NAME}_lib PRIVATE lib/cuda)
target_link_libraries(${PROJECT_NAME}_lib
  CUDA::cudart
  ${PCL_LIBRARIES}
)

target_include_directories(${PROJECT_NAME}_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_auto_add_library(${PROJECT_NAME}_node_core SHARED
  src/euclidean_cluster_node.cpp
)
target_link_libraries(${PROJECT_NAME}_node_core
  ${PCL_LIBRARIES}
  ${PROJECT_NAME}_lib
)

rclcpp_components_register_node(${PROJECT_NAME}_node_core
  PLUGIN "autoware::euclidean_cluster::EuclideanClusterNode"
  EXECUTABLE euclidean_cluster_node
)

ament_auto_add_library(${PROJECT_NAME}_voxel_grid_node_core SHARED
  src/voxel_grid_based_euclidean_cluster_node.cpp
)
target_include_directories(${PROJECT_NAME}_voxel_grid_node_core PRIVATE lib/cuda)
target_link_libraries(${PROJECT_NAME}_voxel_grid_node_core
  ${PCL_LIBRARIES}
  ${PROJECT_NAME}_lib
)

rclcpp_components_register_node(${PROJECT_NAME}_voxel_grid_node_core
  PLUGIN "autoware::euclidean_cluster::VoxelGridBasedEuclideanClusterNode"
  EXECUTABLE voxel_grid_based_euclidean_cluster_node
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_auto_add_gtest(test_voxel_grid_based_euclidean_cluster_fusion
    test/test_voxel_grid_based_euclidean_cluster.cpp
  )
endif()

ament_auto_package(INSTALL_TO_SHARE
    launch
    config
    test
)
