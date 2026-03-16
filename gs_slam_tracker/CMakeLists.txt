cmake_minimum_required(VERSION 3.8)
project(gs_slam_tracker)

# C++ 17 required by ORB-SLAM3
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)

# =============================================================================
# CONFIGURE THESE PATHS for crl@tea
# =============================================================================
# Point to your ORB-SLAM3 build (headless, no Pangolin)
set(ORB_SLAM3_ROOT "$ENV{HOME}/ros2_gs_slam_ws/thirdparty/ORB_SLAM3"
    CACHE PATH "Path to ORB-SLAM3 source root")

# Alternative: if using Photo-SLAM's ORB-SLAM3
# set(ORB_SLAM3_ROOT "$ENV{HOME}/Congthai-5/Photo-SLAM/ORB-SLAM3")
# =============================================================================

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

# ORB-SLAM3 library
set(ORB_SLAM3_INCLUDE_DIRS
    ${ORB_SLAM3_ROOT}/include
    ${ORB_SLAM3_ROOT}/include/CameraModels
    ${ORB_SLAM3_ROOT}/Thirdparty/Sophus
    ${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/DBoW2
    ${ORB_SLAM3_ROOT}/Thirdparty/g2o
)

# The ORB-SLAM3 shared library
find_library(ORB_SLAM3_LIB
    NAMES ORB_SLAM3
    PATHS ${ORB_SLAM3_ROOT}/lib ${ORB_SLAM3_ROOT}/build/lib
    NO_DEFAULT_PATH
)

find_library(DBoW2_LIB
    NAMES DBoW2
    PATHS ${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib
    NO_DEFAULT_PATH
)

find_library(g2o_LIB
    NAMES g2o
    PATHS ${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib
    NO_DEFAULT_PATH
)

if(NOT ORB_SLAM3_LIB)
    message(FATAL_ERROR "ORB-SLAM3 library not found at ${ORB_SLAM3_ROOT}/lib. "
        "Build ORB-SLAM3 first: cd ${ORB_SLAM3_ROOT} && ./build.sh")
endif()

message(STATUS "ORB-SLAM3 lib: ${ORB_SLAM3_LIB}")
message(STATUS "DBoW2 lib: ${DBoW2_LIB}")
message(STATUS "g2o lib: ${g2o_LIB}")

# =============================================================================
# orb_slam3_node executable
# =============================================================================
add_executable(orb_slam3_node src/orb_slam3_node.cpp)

target_include_directories(orb_slam3_node PUBLIC
    ${ORB_SLAM3_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(orb_slam3_node
    ${ORB_SLAM3_LIB}
    ${DBoW2_LIB}
    ${g2o_LIB}
    ${OpenCV_LIBS}
)

ament_target_dependencies(orb_slam3_node
    rclcpp
    sensor_msgs
    geometry_msgs
    nav_msgs
    tf2_ros
    cv_bridge
    message_filters
)

install(TARGETS orb_slam3_node
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME})

ament_package()
